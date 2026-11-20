using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Reflection;
using System.Runtime.Serialization;
using CAVAS.UB_MR.DT.Sensors.Lidar;
using CAVAS.UB_MR.Telemetry;
using ROS2;
using sensor_msgs.msg;
using UnityEngine;

namespace CAVAS.UB_MR.Tests
{
    public static class ResourceLidarChecks
    {
        sealed class Publisher : IPublisher<PointCloud2>
        {
            public string Topic => "/test/modified";
            public bool IsDisposed { get; private set; }
            public PointCloud2 Message;
            public bool Fail;
            public void Publish(PointCloud2 message)
            { if (Fail) throw new InvalidOperationException("Injected publication failure"); Message = message; }
            public void Dispose() => IsDisposed = true;
        }
        static void Set(object instance, string name, object value) => instance.GetType()
            .GetField(name, BindingFlags.NonPublic | BindingFlags.Instance).SetValue(instance, value);
        static T Get<T>(LidarModifier modifier, string name) => (T)typeof(LidarModifier)
            .GetField(name, BindingFlags.NonPublic | BindingFlags.Instance).GetValue(modifier);
        static void Receive(LidarModifier modifier, PointCloud2 message) => typeof(LidarModifier)
            .GetMethod("Receive", BindingFlags.NonPublic | BindingFlags.Instance).Invoke(modifier, new object[] { message });
        static void Check(bool condition, string message) => ResourceTelemetryChecks.Check(condition, message);
        static PointCloud2 Scan(byte value) => new()
        {
            Width = 1, Height = 1, Point_step = 16, Row_step = 16, Is_bigendian = true,
            Fields = new[]
            {
                new PointField { Name = "x", Offset = 0, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "y", Offset = 4, Datatype = PointField.FLOAT32, Count = 1 },
                new PointField { Name = "z", Offset = 8, Datatype = PointField.FLOAT32, Count = 1 }
            },
            Data = new byte[] { value, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 8, 9, 10 }
        };

        static LidarModifier CreateModifier(Publisher publisher, IMonotonicClock clock, params SDFTexture[] sdfs)
        {
            // Exercise the modifier without creating a ROS node.
            var modifier = (LidarModifier)FormatterServices.GetUninitializedObject(typeof(LidarModifier));
            Set(modifier, "clock", clock);
            Set(modifier, "mInput_PCD_Queue", new ConcurrentQueue<TimedMessage<PointCloud2>>());
            Set(modifier, "mOutput_PCD_Queue", new ConcurrentQueue<TimedMessage<PointCloud2>>());
            Set(modifier, "_staged_lock", new object());
            Set(modifier, "_ready_lock", new object());
            Set(modifier, "mActiveSDFs", new List<SDFTexture>());
            Set(modifier, "mWarnedInvalidSDFIndices", new HashSet<int>());
            Set(modifier, "mSDFs", sdfs);
            Set(modifier, "mPointCloudPublisher", publisher);
            return modifier;
        }

        public static void Run()
        {
            var clock = new ResourceTelemetryChecks.Clock();
            using var telemetry = new ResourceTelemetry(clock);
            using var timing = telemetry.RegisterLidar("test");
            var publisher = new Publisher();
            var modifier = CreateModifier(publisher, clock);
            Set(modifier, "telemetry", telemetry); Set(modifier, "timing", timing);
            Check(!modifier.TryModify(null), "Empty queue processed a scan");
            clock.Now = 1; Receive(modifier, Scan(1));
            clock.Now = 2; Receive(modifier, Scan(2));
            clock.Now = 3; var newest = Scan(3); byte[] originalBytes = (byte[])newest.Data.Clone(); Receive(modifier, newest);
            clock.Now = 4; Check(modifier.TryModify(null), "No-SDF bypass failed");
            clock.Now = 4.025; modifier.Publish();
            var sample = timing.Snapshot();
            Check(ReferenceEquals(newest, publisher.Message), "Bypass replaced the original ROS message");
            for (int i = 0; i < originalBytes.Length; i++) Check(originalBytes[i] == newest.Data[i], "Bypass altered payload bytes");
            Check(Math.Abs(sample.ReceiveToPublish.LatestMs.Value - 1025) < .0001, "Newest scan retained an older receipt timestamp");
            Check(sample.Bypass && !sample.Processing.Available, "Bypass added a processing sample");
            Check(telemetry.SensorPayload.Snapshot().ReceivedBytes == 48 && telemetry.SensorPayload.Snapshot().SentBytes == 16,
                "Discarded input bytes or successful publication bytes counted incorrectly");
            clock.Now = 5; Receive(modifier, Scan(5)); Check(modifier.TryModify(null), "Second bypass failed");
            publisher.Fail = true;
            try { modifier.Publish(); throw new Exception("Publication failure was swallowed"); }
            catch (InvalidOperationException) { }
            Check(timing.Snapshot().ReceiveToPublish.SampleTime == sample.ReceiveToPublish.SampleTime,
                "Failed publication created a latency sample");
            Check(telemetry.SensorPayload.Snapshot().SentBytes == 16, "Failed publication counted outgoing bytes");
            var invalid = Scan(6); invalid.Fields[2].Offset = 16;
            Receive(modifier, invalid); Check(!modifier.TryModify(null), "Out-of-bounds XYZ offset processed");
            invalid = Scan(7); invalid.Row_step = 8;
            Check(!PointCloudValidation.HasValidPayload(invalid), "Short row accepted");
            invalid = Scan(8); invalid.Data = new byte[4];
            Receive(modifier, invalid); Check(!modifier.TryModify(null), "Truncated scan processed");
            invalid = Scan(9); invalid.Width = uint.MaxValue;
            Check(!PointCloudValidation.HasCoordinates(invalid), "Overflowing scan dimensions accepted");
            Check(timing.Snapshot().ReceiveToPublish.SampleTime == sample.ReceiveToPublish.SampleTime,
                "Invalid scan altered timing history");
        }

        public static void CheckFullScans(ComputeShader shader, Texture3D texture)
        {
            var sensor = new GameObject("LiDAR scan check");
            LidarModifier modifier = null;
            try
            {
                var volume = new GameObject("Virtual sphere").AddComponent<SDFTexture>();
                volume.transform.SetParent(sensor.transform);
                volume.transform.localPosition = new Vector3(0, 0, 5);
                volume.transform.localScale = Vector3.one * 2;
                volume.sdf = texture;
                var publisher = new Publisher();
                modifier = CreateModifier(publisher, MonotonicClock.Instance, volume);
                Set(modifier, "mLiDARComputeShader", shader);
                Set(modifier, "mKernel", shader.FindKernel("SDFRaymarch"));
                modifier.UpdateSDFRaytraceParameters(100f, 0.001f, 128, 0f);
                typeof(LidarModifier).GetMethod("EnsurePointCapacity", BindingFlags.NonPublic | BindingFlags.Instance)
                    .Invoke(modifier, new object[] { 60_000 });

                var initialInput = Get<ComputeBuffer>(modifier, "mInput_GPU_Buffer");
                CheckFullScan(modifier, publisher, sensor.transform, 56_493);
                Check(ReferenceEquals(initialInput, Get<ComputeBuffer>(modifier, "mInput_GPU_Buffer")),
                    "Scan within the initial capacity reallocated the GPU buffer");

                CheckFullScan(modifier, publisher, sensor.transform, 156_165);
                var grownInput = Get<ComputeBuffer>(modifier, "mInput_GPU_Buffer");
                var grownOutput = Get<ComputeBuffer>(modifier, "mOutput_GPU_Buffer");
                Check(grownInput.count >= 156_499 && grownOutput.count == grownInput.count,
                    "GPU buffers did not grow with spare capacity");
                CheckFullScan(modifier, publisher, sensor.transform, 156_499);
                CheckFullScan(modifier, publisher, sensor.transform, 129);
                Check(ReferenceEquals(grownInput, Get<ComputeBuffer>(modifier, "mInput_GPU_Buffer")) &&
                    ReferenceEquals(grownOutput, Get<ComputeBuffer>(modifier, "mOutput_GPU_Buffer")),
                    "Subsequent scans did not reuse both grown GPU buffers");
            }
            finally
            {
                modifier?.CleanUp();
                UnityEngine.Object.DestroyImmediate(sensor);
            }
        }

        static void CheckFullScan(LidarModifier modifier, Publisher publisher, Transform transform, int count)
        {
            const int pointStep = 16;
            var scan = Scan(0);
            scan.Width = (uint)count;
            scan.Row_step = (uint)(count * pointStep);
            scan.Is_bigendian = !BitConverter.IsLittleEndian;
            var data = new byte[count * pointStep];
            int lastPoint = (count - 1) * pointStep;
            // ROS x is Unity z. The last ray crosses the sphere.
            Buffer.BlockCopy(new[] { 10f, -0.1f, 0.1f }, 0, data, lastPoint, 3 * sizeof(float));
            data[lastPoint + 12] = 42;
            scan.Data = data;

            Receive(modifier, scan);
            Check(modifier.TryModify(transform), $"Active SDF rejected scan with {count} points");
            modifier.Publish();
            Check(ReferenceEquals(scan, publisher.Message) && scan.Width == (uint)count && scan.Data.Length == count * pointStep,
                $"Publication lost points from the {count}-point scan");
            float hit = BitConverter.ToSingle(scan.Data, lastPoint);
            Check(hit > 4.4f && hit < 4.7f && scan.Data[lastPoint + 12] == 42,
                $"Last point in {count}-point scan was not modified correctly");
        }
    }
}
