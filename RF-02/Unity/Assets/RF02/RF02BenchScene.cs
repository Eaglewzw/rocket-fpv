using UnityEngine;

public sealed class RF02BenchScene : MonoBehaviour
{
    public RF02Vehicle vehiclePrefab;
    [Tooltip("Hold the nose level to inspect the ground-to-forward camera travel.")]
    public bool horizontalCameraStand;
    void Start()
    {
        var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
        floor.name = "Test floor";
        floor.transform.position = Vector3.down * .05f;
        floor.transform.localScale = new Vector3(10, .1f, 10);
        var eye = new GameObject("Bench camera").AddComponent<Camera>();
        eye.transform.position = new Vector3(.57f, .36f, .8f);
        eye.transform.LookAt(Vector3.up * .15f);
        eye.nearClipPlane = .01f;
        eye.tag = "MainCamera";
        var sun = new GameObject("Key light").AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.transform.rotation = Quaternion.Euler(42, -32, 0);
        RenderSettings.ambientLight = Color.gray;
        var position=Vector3.up*(horizontalCameraStand?.58f:.015f);
        var rotation=horizontalCameraStand?Quaternion.Euler(90,0,0):Quaternion.identity;
        var vehicle=Instantiate(vehiclePrefab,position,rotation);
        vehicle.name="RF-02";
        if(horizontalCameraStand){
            vehicle.GetComponent<Rigidbody>().isKinematic=true;
            eye.transform.position=new Vector3(.65f,.85f,.65f);
            eye.transform.LookAt(position+Vector3.forward*.16f);
        }
    }
}
