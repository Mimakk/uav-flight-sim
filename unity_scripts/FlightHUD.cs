using UnityEngine;
using UnityEngine.UI;

/// <summary>
/// Minimal on-screen HUD showing live telemetry from UavReceiver.
///
/// Setup: create a Canvas → add a Text (Legacy) or TextMeshPro component,
/// assign it to the 'hudText' field. Then attach this script to any GameObject
/// and drag the UAV's UavReceiver into the 'receiver' field.
/// </summary>
public class FlightHUD : MonoBehaviour
{
    [Header("References")]
    public UavReceiver receiver;
    public Text hudText;              // or use TMPro.TextMeshProUGUI

    [Header("Display")]
    [Tooltip("Convert Unity units back to metres (must match UavReceiver.scaleMetresToUnits)")]
    public float scaleUnitsToMetres = 1.0f;

    void Update()
    {
        if (hudText == null || receiver == null || !receiver.HasData) return;

        var d = receiver.LatestData;

        float altitude  = (float)(-d.z);                              // m ASL
        float airspeed  = (float)d.airspeed;                          // m/s
        float heading   = Mathf.Repeat(Mathf.Rad2Deg * (float)d.psi, 360f);
        float roll      = Mathf.Rad2Deg * (float)d.phi;
        float pitch     = Mathf.Rad2Deg * (float)d.theta;
        float throttle  = (float)d.throttle * 100f;
        float simTime   = (float)d.t;

        hudText.text =
            $"<b>UAV Telemetry</b>\n" +
            $"Time      {simTime,7:F1} s\n" +
            $"Altitude  {altitude,7:F0} m\n" +
            $"Airspeed  {airspeed,7:F1} m/s\n" +
            $"Heading   {heading,7:F0} °\n" +
            $"Roll      {roll,7:F1} °\n" +
            $"Pitch     {pitch,7:F1} °\n" +
            $"Throttle  {throttle,7:F0} %";
    }
}
