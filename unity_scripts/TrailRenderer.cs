using UnityEngine;

/// <summary>
/// Draws a coloured trail behind the UAV (altitude-based colour, like the Python plotter).
/// Attach to the UAV root GameObject.  Requires a TrailRenderer component on the same object.
/// </summary>
[RequireComponent(typeof(UnityEngine.TrailRenderer))]
public class AltitudeTrail : MonoBehaviour
{
    [Header("Altitude colour range")]
    public float minAltitude = 0f;
    public float maxAltitude = 1000f;

    [Header("Colour gradient (low → high altitude)")]
    public Gradient altitudeGradient;

    private UnityEngine.TrailRenderer _trail;

    void Awake()
    {
        _trail = GetComponent<UnityEngine.TrailRenderer>();

        // Default gradient if none assigned: blue (low) → yellow → red (high)
        if (altitudeGradient == null || altitudeGradient.colorKeys.Length == 0)
        {
            altitudeGradient = new Gradient();
            altitudeGradient.SetKeys(
                new GradientColorKey[]
                {
                    new GradientColorKey(new Color(0.07f, 0.42f, 0.98f), 0.0f),
                    new GradientColorKey(new Color(0.99f, 0.82f, 0.10f), 0.5f),
                    new GradientColorKey(new Color(0.94f, 0.28f, 0.22f), 1.0f),
                },
                new GradientAlphaKey[]
                {
                    new GradientAlphaKey(1f, 0f),
                    new GradientAlphaKey(1f, 1f),
                }
            );
        }
    }

    void Update()
    {
        // Unity Y = altitude (after NED conversion)
        float altitude  = transform.position.y;
        float t         = Mathf.InverseLerp(minAltitude, maxAltitude, altitude);
        Color trailColor = altitudeGradient.Evaluate(t);

        _trail.startColor = trailColor;
        _trail.endColor   = new Color(trailColor.r, trailColor.g, trailColor.b, 0f);
    }
}
