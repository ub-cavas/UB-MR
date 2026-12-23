using System.Collections;
using ROS2;
using UnityEngine;
using sensor_msgs.msg;
using CAVAS.UB_MR.ROS2;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System;
using CAVAS.UB_MR.Telemetry;


namespace CAVAS.UB_MR.DT.Sensors.Lidar
{
    public class LidarModifier : SensorModifier
    {
        readonly Agent owner;
        readonly ResourceTelemetry telemetry;
        readonly SensorTelemetry timing;
        readonly IMonotonicClock clock;
        Coroutine subscriptionRoutine;
        volatile bool disposed;
        ComputeShader mLiDARComputeShader;
        int mKernel;
        float mMaxSDFRange = 10f;

        #region Data Queues
        // Incoming Point Clouds
        ConcurrentQueue<TimedMessage<PointCloud2>> mInput_PCD_Queue;
        readonly object _staged_lock = new object();
        Vector4[] mStaged_PCD;
        // Outgoing Point Clouds
        ConcurrentQueue<TimedMessage<PointCloud2>> mOutput_PCD_Queue;
        readonly object _ready_lock = new object();
        Vector4[] mReadyPCD;
        // GPU Buffers
        ComputeBuffer mInput_GPU_Buffer;
        ComputeBuffer mOutput_GPU_Buffer;
        #endregion

        #region ROS2
        ROS2Node mNode;
        ISubscription<PointCloud2> mPointCloudSubscriber;
        IPublisher<PointCloud2> mPointCloudPublisher;
        #endregion
        
        #region SDF
        readonly IReadOnlyList<SDFTexture> mSDFs;
        readonly List<SDFTexture> mActiveSDFs = new List<SDFTexture>();
        readonly HashSet<int> mWarnedInvalidSDFIndices = new HashSet<int>();
        #endregion

        public LidarModifier(Agent inOwner, string inTopicName, int inRaysPerScan, ComputeShader inComputeShader, ROS2Node inNode, QualityOfServiceProfile inQoSProfile, IReadOnlyList<SDFTexture> inSDFs)
        {
            // -- Cache the provided compute shader --
            this.mLiDARComputeShader = inComputeShader;

            // -- Set up subscriptions to LiDAR topics and create topic for modified LiDAR data
            this.mNode = inNode;
            owner = inOwner;
            telemetry = inOwner.Telemetry;
            clock = telemetry?.Clock ?? MonotonicClock.Instance;
            timing = telemetry?.RegisterLidar(inOwner.name + " · " + inTopicName);
            this.mPointCloudPublisher = inNode.CreatePublisher<PointCloud2>(inTopicName + "_modified");
            // Set up Queues
            this.mInput_PCD_Queue = new ConcurrentQueue<TimedMessage<PointCloud2>>();
            this.mOutput_PCD_Queue = new ConcurrentQueue<TimedMessage<PointCloud2>>();
            subscriptionRoutine = inOwner.StartCoroutine(Subscribe_To_PCD2(inTopicName, inQoSProfile, inRaysPerScan));

            this.mKernel = this.mLiDARComputeShader.FindKernel("SDFRaymarch");
            this.mSDFs = inSDFs ?? Array.Empty<SDFTexture>();
            // Global for ALL SDFs
            // (Default Parameters)
            float maxDistance = 10f;
            float hitThreshold = 0.0001f;
            int maxIterations = 128;
            this.UpdateSDFRaytraceParameters(maxDistance, hitThreshold, maxIterations);
        }

        #region ROS2 Subscription Initialization
        IEnumerator Subscribe_To_PCD2(string inTopicName, QualityOfServiceProfile inQoSProfile, int inCount)
        {
            // -- Optimization: Pre-allocate CPU and GPU buffers for the expected scan size.
            // Buffers grow on demand in EnsureCapacity if a sensor sends larger scans. --
            EnsureCapacity(inCount);
            Debug.Log($"LiDAR buffers created for {inCount} points.");
            yield return new WaitForSeconds(0.5f);

            // LiDAR Queued for GPU Processing
            this.mPointCloudSubscriber = this.mNode.CreateSubscription<PointCloud2>(inTopicName, Receive, inQoSProfile);
            Debug.Log("Subscribed to: " + inTopicName);
        }

        public override void Publish()
        {
            if (disposed) return;
            var scan = DequeuePCD(this.mOutput_PCD_Queue);
            if (scan == null) return;
            this.mPointCloudPublisher.Publish(scan.Message);
            timing?.RecordPublished(scan.ReceivedAt, scan.Bypass);
            telemetry?.SensorPayload.AddSent(scan.Message.Data.LongLength);
        }

        void Receive(PointCloud2 message)
        {
            double receivedAt = clock.Seconds;
            if (disposed) return;
            telemetry?.SensorPayload.AddReceived(message?.Data?.LongLength ?? 0);
            EnqueuePCD(new TimedMessage<PointCloud2>(message, receivedAt), mInput_PCD_Queue);
        }

        PointCloud2 ModifyPCD_InPlace(PointCloud2 inOriginalMessage, Vector4[] inNewData)
        {
            const byte FLOAT32 = PointField.FLOAT32;
            int xOff = -1, yOff = -1, zOff = -1;
            foreach (var f in inOriginalMessage.Fields)
            {
                if (f == null || f.Datatype != FLOAT32) continue;
                switch (f.Name)
                {
                    case "x": xOff = (int)f.Offset; break;
                    case "y": yOff = (int)f.Offset; break;
                    case "z": zOff = (int)f.Offset; break;
                }
            }

            int width = (int)inOriginalMessage.Width;
            int height = (int)inOriginalMessage.Height;
            int pointStep = (int)inOriginalMessage.Point_step;
            int rowStep = (int)inOriginalMessage.Row_step;

            // --- Write function (handles endianness) ---
            unsafe void WriteF32(byte* ptr, float value)
            {
                if (!inOriginalMessage.Is_bigendian)
                {
                    *(float*)ptr = value;
                }
                else
                {
                    uint u = *(uint*)&value;
                    ptr[0] = (byte)(u >> 24);
                    ptr[1] = (byte)(u >> 16);
                    ptr[2] = (byte)(u >> 8);
                    ptr[3] = (byte)(u >> 0);
                }
            }

            // --- Write modified points back into PointCloud2.Data ---
            unsafe
                {
                    fixed (byte* pBase = inOriginalMessage.Data)
                    {
                        int idx = 0;
                        for (int rIdx = 0; rIdx < height; rIdx++)
                        {
                            byte* row = pBase + (long)rIdx * rowStep;
                            for (int cIdx = 0; cIdx < width; cIdx++)
                            {
                                byte* pt = row + (long)cIdx * pointStep;

                                // Convert back to ROS coordinate frame
                                Vector3 v3 = new Vector3(inNewData[idx].x, inNewData[idx].y, inNewData[idx].z);
                                Vector3 rosPos = Ros2Utility.UnityToRos2Position(v3);

                                WriteF32(pt + xOff, rosPos.x);
                                WriteF32(pt + yOff, rosPos.y);
                                WriteF32(pt + zOff, rosPos.z);

                                idx++;
                            }
                        }
                    }
                }

            return inOriginalMessage;
        }

        #endregion

        #region Data Queue Operations
        void EnqueuePCD(TimedMessage<PointCloud2> scan, ConcurrentQueue<TimedMessage<PointCloud2>> inQueue)
        {
            if (disposed) return;
            PointCloud2 inPointCloud = scan.Message;
            if (inPointCloud == null || inPointCloud.Data == null || inPointCloud.Fields == null)
            {
                Debug.LogWarning("Invalid PointCloud2!");
                return;
            }
            inQueue.Enqueue(scan);
            while (inQueue.Count > 2) inQueue.TryDequeue(out _);
        }
        
        /// <summary>
        /// Pops the MOST RECENT PCD, older messages are discarded 
        /// </summary>
        /// <param name="inQueue"></param>
        /// <returns></returns>
        TimedMessage<PointCloud2> DequeuePCD(ConcurrentQueue<TimedMessage<PointCloud2>> inQueue)
        {
            TimedMessage<PointCloud2> retPCD = null;
            while (inQueue.TryDequeue(out var pcd))
                retPCD = pcd;
            return retPCD;
        }


        void StagePCD(PointCloud2 inPointCloud)
        {
            if (inPointCloud == null || inPointCloud.Data == null || inPointCloud.Fields == null)
            {
                Debug.LogWarning("Invalid Incoming PointCloud2.");
                return;
            }
            
            // --- Find x,y,z fields (expect FLOAT32s) ---
            const byte FLOAT32 = PointField.FLOAT32; // 7
            int xOff = -1, yOff = -1, zOff = -1;
            foreach (var f in inPointCloud.Fields)
            {
                if (f == null || f.Datatype != FLOAT32) continue;
                switch (f.Name)
                {
                    case "x": xOff = (int)f.Offset; break;
                    case "y": yOff = (int)f.Offset; break;
                    case "z": zOff = (int)f.Offset; break;
                }
            }
            if (xOff < 0 || yOff < 0 || zOff < 0)
            {
                Debug.LogWarning("PointCloud2 is missing float32 x/y/z fields.");
                return;
            }
            
            // --- Dimensions & sanity ---
            int width  = (int)inPointCloud.Width;
            int height = (int)inPointCloud.Height;
            int count  = width * height;
            int pointStep = (int)inPointCloud.Point_step; // bytes per point
            int rowStep   = (int)inPointCloud.Row_step;   // bytes per row
            if (count <= 0 || pointStep <= 0 || rowStep < pointStep)
            {
                Debug.LogWarning("PointCloud2 has invalid dimensions/steps.");
                return;
            }
            long expectedBytes = (long)(height - 1) * rowStep + (long)width * pointStep;
            if (inPointCloud.Data.LongLength < expectedBytes)
            {
                Debug.LogWarning("PointCloud2 data buffer is smaller than expected.");
                return;
            }
            // Some publishers may set row_step == width*point_step; tolerate both
            if (inPointCloud.Data.Length < (height - 1) * rowStep + width * pointStep)
            {
                Debug.LogWarning("PointCloud2 data buffer is smaller than expected.");
                return;
            }
            
            // --- Read function (handles endianness) ---
            unsafe float ReadF32(byte* ptr)
            {
                if (!inPointCloud.Is_bigendian)
                    return *(float*)ptr;
                else
                {
                    // Big-endian: byte-swap
                    uint u = ((uint)ptr[0] << 24) | ((uint)ptr[1] << 16) | ((uint)ptr[2] << 8) | ((uint)ptr[3] << 0);
                    return *(float*)&u;
                }
            }

            // -- Write into this.mStaged_PCD... use a lock to ensure mutual exclusion --
            lock (this._staged_lock)
            {
                unsafe
                {
                    fixed (byte* pBase = inPointCloud.Data)
                    {
                        int idx = 0;
                        for (int rIdx = 0; rIdx < height; rIdx++)
                        {
                            byte* row = pBase + (long)rIdx * rowStep;
                            for (int cIdx = 0; cIdx < width; cIdx++)
                            {
                                byte* pt = row + (long)cIdx * pointStep;
                                float x = ReadF32(pt + xOff);
                                float y = ReadF32(pt + yOff);
                                float z = ReadF32(pt + zOff);
                                Vector3 point = Ros2Utility.Ros2ToUnityPosition(new Vector3(x, y, z));
                                this.mStaged_PCD[idx++] = new Vector4(point.x, point.y, point.z, 0.0f);
                            }
                        }
                    }
                }
            }
        }

        #endregion

        #region SDF Operations
        /// <summary>
        /// This is mostly a Debugging Method ... don't call it in Update() if in production 
        /// </summary>
        /// <param name="inMaxDistance"></param>
        /// <param name="inHitThreshold"></param>
        /// <param name="inMaxIterations"></param>
        /// <param name="inMargin"></param>
        public void UpdateSDFRaytraceParameters(float inMaxDistance, float inHitThreshold, int inMaxIterations, float inMargin = 0.05f)
        {
            this.mMaxSDFRange = inMaxDistance;
            this.mLiDARComputeShader.SetFloat("_Margin", inMargin);
            this.mLiDARComputeShader.SetFloat("_MaxDistance", inMaxDistance);
            this.mLiDARComputeShader.SetFloat("_HitThreshold", inHitThreshold);
            this.mLiDARComputeShader.SetInt("_MaxIterations", inMaxIterations);
        }

        void UpdateLidarTransforms(Transform inTransform)
        {
            // Update LiDAR Transform on Compute Shader
            this.mLiDARComputeShader.SetVector("_RayOriginWorld", inTransform.position);
            Matrix4x4 rs = Matrix4x4.TRS(Vector3.zero, inTransform.rotation, inTransform.lossyScale);
            this.mLiDARComputeShader.SetMatrix("_LocalToWorldRS", rs);
            this.mLiDARComputeShader.SetMatrix("_WorldToLocalRS", rs.inverse);
        }

        void BindSDF(SDFTexture inSDF)
        {
            this.mLiDARComputeShader.SetTexture(this.mKernel, "_SDF", inSDF.sdf);
            this.mLiDARComputeShader.SetMatrix("_WorldToSDFSpace", inSDF.worldToSDFTexCoords);
            this.mLiDARComputeShader.SetMatrix("_SDFToWorldSpace", inSDF.worldToSDFTexCoords.inverse);
        }

        List<SDFTexture> GetActiveSDFs(Transform inTransform)
        {
            this.mActiveSDFs.Clear();

            for (int i = 0; i < this.mSDFs.Count; i++)
            {
                SDFTexture sdf = this.mSDFs[i];
                if (sdf == null || sdf.sdf == null)
                {
                    if (this.mWarnedInvalidSDFIndices.Add(i))
                    {
                        Debug.LogWarning($"Skipping invalid SDF entry at index {i} for LiDAR modifier.");
                    }
                    continue;
                }

                if (Vector3.Distance(inTransform.position, sdf.transform.position) <= this.mMaxSDFRange)
                {
                    this.mActiveSDFs.Add(sdf);
                }
            }

            return this.mActiveSDFs;
        }
        #endregion

        /// <summary>
        /// Modifies the most recently received point cloud.
        /// This function should be called from the main thread.
        /// </summary>
        /// <param name="inTransform"></param>
        public bool TryModify(Transform inTransform)
        {
            if (disposed) return false;
            // No-op if no data
            var scan = DequeuePCD(this.mInput_PCD_Queue);
            if (scan == null) return false;
            double startedAt = clock.Seconds;
            PointCloud2 originalPCD = scan.Message;
            if (!PointCloudValidation.HasCoordinates(originalPCD)) return false;

            List<SDFTexture> activeSDFs = GetActiveSDFs(inTransform);
            if (activeSDFs.Count == 0)
            {
                EnqueuePCD(new TimedMessage<PointCloud2>(originalPCD, scan.ReceivedAt, true), this.mOutput_PCD_Queue);
                return true;
            }

            int count = (int)originalPCD.Width * (int)originalPCD.Height;
            // Grow the CPU/GPU buffers if this scan is larger than any seen so far.
            EnsureCapacity(count);
            const int THREADS = 128; // ** MUST MATCH COMPUTE SHADER **
            int groupsX = (count + THREADS - 1) / THREADS;

            // -- Update GPU cached transforms of the LiDAR --
            UpdateLidarTransforms(inTransform);
            this.mLiDARComputeShader.SetInt("_PointCount", count);

            // -- Prepare GPU data buffers with new data --
            StagePCD(originalPCD); // (atomically) updates this.mStaged_PCD
            this.mInput_GPU_Buffer.SetData(this.mStaged_PCD, 0, 0, count);

            ComputeBuffer currentBuffer = this.mInput_GPU_Buffer;
            ComputeBuffer nextBuffer = this.mOutput_GPU_Buffer;

            foreach (SDFTexture sdf in activeSDFs)
            {
                BindSDF(sdf);
                this.mLiDARComputeShader.SetBuffer(this.mKernel, "_Points", currentBuffer);
                this.mLiDARComputeShader.SetBuffer(this.mKernel, "_ModifiedPoints", nextBuffer);
                this.mLiDARComputeShader.Dispatch(this.mKernel, groupsX, 1, 1);

                ComputeBuffer temp = currentBuffer;
                currentBuffer = nextBuffer;
                nextBuffer = temp;
            }

            lock (_ready_lock) // NOTE: I suspect this is where the main thread spends most of its time
            {
                currentBuffer.GetData(this.mReadyPCD, managedBufferStartIndex: 0, computeBufferStartIndex: 0, count: count);
                // -- Create new message with GPU results --
                PointCloud2 pcd = ModifyPCD_InPlace(originalPCD, this.mReadyPCD);
                timing?.RecordProcessing(startedAt);
                EnqueuePCD(new TimedMessage<PointCloud2>(pcd, scan.ReceivedAt), this.mOutput_PCD_Queue);
            }
            return true;
        }

        /// <summary>
        /// Ensures the staging arrays and compute buffers can hold <paramref name="inCount"/> points.
        /// Capacity doubles until it fits, so a sensor's first full scan triggers at most a few
        /// reallocations and later scans reuse the buffers. Must be called from the main thread.
        /// </summary>
        void EnsureCapacity(int inCount)
        {
            int current = this.mStaged_PCD?.Length ?? 0;
            if (inCount <= current && this.mInput_GPU_Buffer != null && this.mOutput_GPU_Buffer != null) return;

            int capacity = current > 0 ? current : Math.Max(inCount, 1);
            while (capacity < inCount) capacity = capacity > int.MaxValue / 2 ? inCount : capacity * 2;

            const int stride = sizeof(float) * 4;
            lock (this._staged_lock) this.mStaged_PCD = new Vector4[capacity];
            lock (this._ready_lock) this.mReadyPCD = new Vector4[capacity];
            this.mInput_GPU_Buffer?.Release();
            this.mOutput_GPU_Buffer?.Release();
            this.mInput_GPU_Buffer = new ComputeBuffer(capacity, stride, ComputeBufferType.Structured);
            this.mOutput_GPU_Buffer = new ComputeBuffer(capacity, stride, ComputeBufferType.Structured);
            if (current > 0) Debug.Log($"LiDAR buffers grown from {current} to {capacity} points for a {inCount}-point scan.");
        }

        public override void CleanUp()
        {
            if (disposed) return;
            disposed = true;
            timing?.Dispose();
            if (owner != null && subscriptionRoutine != null) owner.StopCoroutine(subscriptionRoutine);
            subscriptionRoutine = null;
            this.mInput_GPU_Buffer?.Release();
            this.mOutput_GPU_Buffer?.Release();
            this.mInput_GPU_Buffer = null;
            this.mOutput_GPU_Buffer = null;
            if (Ros2cs.Ok())
            {
                if (mPointCloudSubscriber != null) mNode.RemoveSubscription<PointCloud2>(mPointCloudSubscriber);
                if (mPointCloudPublisher != null) mNode.RemovePublisher<PointCloud2>(mPointCloudPublisher);
            }
            mPointCloudSubscriber = null;
            mPointCloudPublisher = null;
            while (mInput_PCD_Queue.TryDequeue(out _)) { }
            while (mOutput_PCD_Queue.TryDequeue(out _)) { }

        }

    }
}
