using UnityEngine;
#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
#endif

/// <summary>
/// Smooth third-person camera that follows the UAV.
/// Attach to a Camera GameObject.
/// </summary>
public class CameraFollow : MonoBehaviour
{
    [Header("Target")]
    public Transform target;           // drag the UAV root here

    [Header("Offset (local to target)")]
    public Vector3 offset = new Vector3(0f, 3f, -12f);

    [Header("Smoothing")]
    public float positionDamp = 5f;
    public float lookDamp     = 8f;

    [Header("Free-look (mouse)")]
    public bool  enableMouseOrbit = true;
    public float mouseSensitivity = 3f;

    private float _orbitYaw;
    private float _orbitPitch;

    void LateUpdate()
    {
        if (target == null) return;

        // Optional: let the user orbit around the UAV with right-mouse-button
        if (enableMouseOrbit)
        {
#if ENABLE_INPUT_SYSTEM
            var mouse = Mouse.current;
            if (mouse != null && mouse.rightButton.isPressed)
            {
                Vector2 delta = mouse.delta.ReadValue() * 0.05f;
                _orbitYaw   += delta.x * mouseSensitivity;
                _orbitPitch -= delta.y * mouseSensitivity;
                _orbitPitch  = Mathf.Clamp(_orbitPitch, -60f, 60f);
            }
#else
            if (Input.GetMouseButton(1))
            {
                _orbitYaw   += Input.GetAxis("Mouse X") * mouseSensitivity;
                _orbitPitch -= Input.GetAxis("Mouse Y") * mouseSensitivity;
                _orbitPitch  = Mathf.Clamp(_orbitPitch, -60f, 60f);
            }
#endif
        }

        // Build desired camera position
        Quaternion orbitRot   = Quaternion.Euler(_orbitPitch, _orbitYaw, 0f);
        Vector3 desiredOffset = orbitRot * offset;
        Vector3 desiredPos    = target.position + desiredOffset;

        // Smooth position
        transform.position = Vector3.Lerp(transform.position, desiredPos,
                                          positionDamp * Time.deltaTime);

        // Smooth look-at
        Quaternion desiredRot = Quaternion.LookRotation(
            target.position - transform.position, Vector3.up);
        transform.rotation = Quaternion.Slerp(transform.rotation, desiredRot,
                                              lookDamp * Time.deltaTime);
    }
}
