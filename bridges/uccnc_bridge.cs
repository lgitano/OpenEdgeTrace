// OpenEdgeTrace UDP Bridge for UCCNC (Port 5055)
using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;

namespace OpenEdgeTraceBridge
{
    public class UdpBridgeWorker
    {
        private UdpClient _udp;
        private volatile bool _running;
        private readonly dynamic _uc; // UCCNC Plugininterface instance

        public UdpBridgeWorker(dynamic ucInterface)
        {
            _uc = ucInterface;
        }

        public void Start(int port = 5055)
        {
            _udp = new UdpClient(new IPEndPoint(IPAddress.Loopback, port));
            _udp.Client.ReceiveTimeout = 100;
            _running = true;
            new Thread(ListenLoop) { IsBackground = true }.Start();
        }

        private void ListenLoop()
        {
            var remote = new IPEndPoint(IPAddress.Any, 0);
            while (_running)
            {
                try
                {
                    byte[] raw = _udp.Receive(ref remote);
                    string msg = Encoding.UTF8.GetString(raw);

                    if (msg.Contains("\"cmd\":\"jog\""))
                    {
                        double vx = ExtractVal(msg, "vx");
                        double vy = ExtractVal(msg, "vy");
                        _uc.AS3jog(0, vx * 60.0); // Axis 0 = X (mm/min)
                        _uc.AS3jog(1, vy * 60.0); // Axis 1 = Y (mm/min)
                    }
                    else if (msg.Contains("\"cmd\":\"stop\""))
                    {
                        _uc.AS3jog(0, 0.0);
                        _uc.AS3jog(1, 0.0);
                    }

                    double x = _uc.GetXpos();
                    double y = _uc.GetYpos();
                    string reply = $"{{\"x\":{x:F4},\"y\":{y:F4},\"state\":\"Ready\"}}";
                    byte[] outBytes = Encoding.UTF8.GetBytes(reply);
                    _udp.Send(outBytes, outBytes.Length, remote);
                }
                catch { }
            }
        }

        private static double ExtractVal(string json, string key)
        {
            var m = Regex.Match(json, $"\"{key}\":([-0-9.]+)");
            return m.Success ? double.Parse(m.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture) : 0.0;
        }

        public void Stop()
        {
            _running = false;
            _udp?.Close();
        }
    }
}
