using System;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

/// <summary>
/// Receives UAV flight-state packets from the Python simulator via UDP
/// and drives a GameObject's position and rotation in real time.
///
/// Attach to the UAV root GameObject.
/// Coordinate conversion: NED (North-East-Down) → Unity (Y-up, Z-forward, X-right)
///   Unity.x  =  NED.y   (East)
///   Unity.y  = -NED.z   (−Down = Up)
///   Unity.z  =  NED.x   (North)
/// </summary>
public class UavReceiver : MonoBehaviour
{
    [Header("Network")]
    [Tooltip("UDP port to listen on (must match Python --port)")]
    public int listenPort = 5005;

    [Header("Scene Scale")]
    [Tooltip("Divide real-world metres by this to get Unity units. "
           + "1.0 = 1 m per unit; 10.0 = compress 10 m into 1 unit.")]
    public float scaleMetresToUnits = 1.0f;

    [Header("Smoothing")]
    [Tooltip("Positional lerp speed (higher = snappier). 0 = no smoothing.")]
    public float positionLerpSpeed = 20f;
    [Tooltip("Rotational slerp speed.")]
    public float rotationSlerpSpeed = 20f;

    [Header("Debug")]
    public bool showGizmos = true;

    // ── Runtime state (written by UDP thread, read by Update) ────────
    private Vector3    _targetPosition;
    private Quaternion _targetRotation;
    private FlightData _latest;
    private bool       _hasData;

    private UdpClient  _udp;
    private Thread     _thread;
    private volatile bool _running;

    // ── MonoBehaviour ────────────────────────────────────────────────

    void Start()
    {
        _targetPosition = transform.position;
        _targetRotation = transform.rotation;

        _udp     = new UdpClient(listenPort);
        _running = true;
        _thread  = new Thread(ReceiveLoop) { IsBackground = true };
        _thread.Start();

        Debug.Log($"[UavReceiver] Listening on UDP port {listenPort}");
    }

    void Update()
    {
        if (!_hasData) return;

        // Smooth position and rotation on the main thread
        float dt = Time.deltaTime;

        if (positionLerpSpeed > 0)
            transform.position = Vector3.Lerp(
                transform.position, _targetPosition, positionLerpSpeed * dt);
        else
            transform.position = _targetPosition;

        if (rotationSlerpSpeed > 0)
            transform.rotation = Quaternion.Slerp(
                transform.rotation, _targetRotation, rotationSlerpSpeed * dt);
        else
            transform.rotation = _targetRotation;
    }

    void OnDestroy()
    {
        _running = false;
        _udp?.Close();
        _thread?.Join(200);
    }

    // ── UDP receive loop (background thread) ─────────────────────────

    private void ReceiveLoop()
    {
        var endpoint = new IPEndPoint(IPAddress.Any, listenPort);
        while (_running)
        {
            try
            {
                byte[] raw  = _udp.Receive(ref endpoint);
                string json = Encoding.UTF8.GetString(raw).Trim();
                if (string.IsNullOrEmpty(json)) continue;

                FlightData d = JsonUtility.FromJson<FlightData>(json);
                _latest = d;

                // ── NED → Unity coordinate conversion ─────────────────
                // NED: x=North, y=East, z=Down  (z negative = above ground)
                // Unity: x=East, y=Up, z=North
                Vector3 unityPos = new Vector3(
                    (float)d.y,
                    (float)(-d.z),
                    (float)d.x
                ) / scaleMetresToUnits;

                // ── Euler angle conversion ─────────────────────────────
                // NED phi=roll, theta=pitch, psi=yaw(heading)
                // Unity uses left-handed rotations; Y is up.
                //
                //   Unity X rotation (pitch): NED pitch nose-up = Unity -X (forward tilts up)
                //   Unity Y rotation (yaw):   NED heading CW    = Unity +Y CW ✓
                //   Unity Z rotation (roll):  NED right-bank    = Unity +Z ✓
                float rollDeg  =  Mathf.Rad2Deg * (float)d.phi;
                float pitchDeg = -Mathf.Rad2Deg * (float)d.theta;
                float yawDeg   =  Mathf.Rad2Deg * (float)d.psi;

                Quaternion unityRot = Quaternion.Euler(pitchDeg, yawDeg, rollDeg);

                // Write targets (read by Update on main thread)
                _targetPosition = unityPos;
                _targetRotation = unityRot;
                _hasData        = true;
            }
            catch (SocketException)
            {
                // Socket closed on exit — normal
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"[UavReceiver] Parse error: {ex.Message}");
            }
        }
    }

    // ── Gizmo ────────────────────────────────────────────────────────

    void OnDrawGizmos()
    {
        if (!showGizmos || !_hasData) return;
        Gizmos.color = Color.cyan;
        Gizmos.DrawLine(transform.position,
                        transform.position + transform.forward * 5f);
        Gizmos.color = Color.green;
        Gizmos.DrawWireSphere(transform.position, 1f);
    }

    // ── Public accessors (for HUD scripts) ───────────────────────────

    public FlightData LatestData => _latest;
    public bool HasData => _hasData;

    // ── Packet schema (must match Python JSON keys exactly) ──────────

    [Serializable]
    public class FlightData
    {
        public double t;
        public double x, y, z;
        public double phi, theta, psi;
        public double airspeed;
        public double throttle;
    }
}
