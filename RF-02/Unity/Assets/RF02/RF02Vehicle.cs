using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.Rendering;

[RequireComponent(typeof(Rigidbody))]
public sealed class RF02Vehicle : MonoBehaviour
{
    [Serializable] public class Group { public string name; public int rotor,count; public bool cameraMount; public float[] color; }
    [Serializable] public class Rotor { public float[] position; }
    [Serializable] public class Hull { public string name; public float[] center,size; public float pitchDegrees; public bool cameraMount; }
    [Serializable] public class Layout {
        public Group[] groups; public Rotor[] rotors; public Hull[] collisions;
        public float mass,k; public float[] com,principal,principalUp,principalForward,cameraPosition,cameraForward;
        public float pitchMin,pitchMax,pitchDefault; public float[] cameraPivot,cameraOffset;
    }
    public TextAsset layoutData, geometryData;
    public Transform[] rotorHubs=new Transform[4];
    public Camera fpv;
    [SerializeField] private Transform cameraPivot;
    [Range(0f,90f),Tooltip("Body-relative. With the nose level and the window below, 0 looks straight down and 90 looks forward.")]
    public float cameraPitchDeg=35f;
    public float SetCameraPitch(float degrees) {
        if(float.IsNaN(degrees)||float.IsInfinity(degrees)) throw new ArgumentOutOfRangeException("degrees");
        cameraPitchDeg=Mathf.Clamp(degrees,layout==null?0f:layout.pitchMin,layout==null?90f:layout.pitchMax);
        if(cameraPivot!=null)cameraPivot.localRotation=Quaternion.AngleAxis(-cameraPitchDeg,Vector3.right);
        return cameraPitchDeg;
    }
    [Tooltip("Simulation-only motor velocity commands, in radians per second.")]
    public float[] speedCommand=new float[4];
    private readonly float[] speeds=new float[4];
    private Rigidbody body;
    private Layout layout;
    private readonly List<UnityEngine.Object> generated=new List<UnityEngine.Object>();
    public static Vector3 V(float[] a) {return new Vector3(a[0],a[1],a[2]);}
    private Transform Child(string label,Transform parent) {
        var t=new GameObject(label).transform;t.SetParent(parent,false);return t;
    }
    public void Construct(Action<Mesh,string> storeMesh=null,Action<Material,string> storeMaterial=null) {
        layout=JsonUtility.FromJson<Layout>(layoutData.text);body=GetComponent<Rigidbody>();
        body.mass=layout.mass;
        if(rotorHubs.Length!=4)rotorHubs=new Transform[4];
        if(rotorHubs[0]==null) {
            cameraPivot=Child("Camera pitch",transform);
            cameraPivot.localPosition=V(layout.cameraPivot);
            for(int i=0;i<4;i++){rotorHubs[i]=Child("Rotor "+i,transform);rotorHubs[i].localPosition=V(layout.rotors[i].position);}
            using(var rd=new BinaryReader(new MemoryStream(geometryData.bytes))){
                foreach(var g in layout.groups){
                    string label=(g.rotor<0?"Body":("Rotor"+g.rotor))+"_"+g.name;
                    Vector3[] vertices=new Vector3[g.count];int[] ix=new int[g.count];
                    for(int i=0;i<vertices.Length;i++){vertices[i]=new Vector3(rd.ReadSingle(),rd.ReadSingle(),rd.ReadSingle());ix[i]=i;}
                    var mesh=new Mesh{name=label,indexFormat=IndexFormat.UInt32};
                    mesh.vertices=vertices;mesh.triangles=ix;mesh.RecalculateNormals();mesh.RecalculateBounds();
                    Shader shader=GraphicsSettings.currentRenderPipeline!=null?Shader.Find("Universal Render Pipeline/Lit"):Shader.Find("Standard");
                    var mat=new Material(shader??Shader.Find("Standard")){name=label,color=new Color(g.color[0],g.color[1],g.color[2],g.color[3])};
                    if(g.color[3]<1f){
                        if(mat.HasProperty("_Surface"))mat.SetFloat("_Surface",1);
                        if(mat.HasProperty("_Mode"))mat.SetFloat("_Mode",2);
                        mat.SetOverrideTag("RenderType","Transparent");
                        mat.SetInt("_SrcBlend",(int)BlendMode.SrcAlpha);
                        mat.SetInt("_DstBlend",(int)BlendMode.OneMinusSrcAlpha);
                        mat.SetInt("_ZWrite",0);
                        mat.EnableKeyword("_ALPHABLEND_ON");
                        mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
                        mat.SetShaderPassEnabled("ShadowCaster",false);
                        mat.renderQueue=(int)RenderQueue.Transparent;
                    }
                    if(storeMesh!=null)storeMesh(mesh,label);else generated.Add(mesh);
                    if(storeMaterial!=null)storeMaterial(mat,label);else generated.Add(mat);
                    var child=Child(label,g.cameraMount?cameraPivot:g.rotor<0?transform:rotorHubs[g.rotor]);
                    child.gameObject.AddComponent<MeshFilter>().sharedMesh=mesh;child.gameObject.AddComponent<MeshRenderer>().sharedMaterial=mat;
                }
                if(rd.BaseStream.Position!=rd.BaseStream.Length)throw new InvalidDataException("Unexpected RF02 mesh payload");
            }
            foreach(var hull in layout.collisions){var t=Child(hull.name+" collision",hull.cameraMount?cameraPivot:transform);t.localPosition=V(hull.center);t.localRotation=Quaternion.Euler(hull.pitchDegrees,0,0);t.gameObject.AddComponent<BoxCollider>().size=V(hull.size);}
            var cameraNode=Child("FPV",cameraPivot);
            fpv=cameraNode.gameObject.AddComponent<Camera>();fpv.enabled=false;fpv.nearClipPlane=.0005f;fpv.farClipPlane=200;
            fpv.aspect=4f/3;fpv.fieldOfView=Camera.HorizontalToVerticalFieldOfView(123,fpv.aspect);
        }
        fpv.transform.localPosition=V(layout.cameraOffset);
        fpv.transform.localRotation=Quaternion.identity;
        SetCameraPitch(cameraPitchDeg);
        body.centerOfMass=V(layout.com);
        body.inertiaTensor=V(layout.principal);
        body.inertiaTensorRotation=Quaternion.LookRotation(V(layout.principalForward),V(layout.principalUp));
    }
    void Awake(){if(speedCommand==null || speedCommand.Length!=4)speedCommand=new float[4];Construct();}
    void OnDestroy(){foreach(var resource in generated)Destroy(resource);}
    void LateUpdate(){SetCameraPitch(cameraPitchDeg);}
    void FixedUpdate(){
        for(int i=0;i<4;i++){
            float desired=Mathf.Clamp(speedCommand[i],0,2200),dt=Time.fixedDeltaTime;
            float timeConstant = desired > speeds[i] ? .02f : .04f;
            speeds[i]=Mathf.Lerp(speeds[i],desired,1-Mathf.Exp(-dt/timeConstant));
            float thrust=layout.k*speeds[i]*speeds[i],sign=(i%2==0)?1:-1;
            body.AddForceAtPosition(transform.up*thrust,rotorHubs[i].position,ForceMode.Force);
            // Positive Unity yaw is clockwise when seen from above.
            body.AddTorque(transform.up*(sign*.012f*thrust),ForceMode.Force);
            rotorHubs[i].Rotate(Vector3.up,-sign*speeds[i]*Mathf.Rad2Deg*dt/10f,Space.Self);
        }
    }
}
