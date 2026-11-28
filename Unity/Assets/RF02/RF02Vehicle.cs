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
    [Serializable] public class AeroSettings {
        public bool enableAerodynamics=true;
        public Vector3 localCP=new Vector3(0,.174f,0);
        [Min(0)] public float airDensity=1.225f, axialArea=.00636f, axialCd=.35f, sideArea=.0252f, sideCd=1.05f;
        [Min(0)] public float normalLift=.12f, angularDamping=.0012f, inflowLoss=2.45f;
        [Tooltip("Extra air-relative damping at the centre of mass for keyboard and gamepad flight (N per m/s).")]
        [Min(0)] public float gameLinearDamping=.25f;
        [Range(.1f,1f)] public float inflowShielding=.90f;
    }
    [Serializable] public class Layout {
        public Group[] groups; public Rotor[] rotors; public Hull[] collisions;
        public float mass,k; public float[] com,principal,principalUp,principalForward,cameraPosition,cameraForward;
        public float pitchMin,pitchMax,pitchDefault; public float[] cameraPivot,cameraOffset;
        public AeroSettings aerodynamics;
    }
    public AeroSettings aero=new AeroSettings();
    public bool useLayoutAerodynamics;
    public Vector3 windVelocity;
    public readonly bool[] propStruck=new bool[4];
    public readonly float[] motorThrust=new float[4];
    readonly Collider[] discs=new Collider[4];
    public float LastStrikeSpeed {get; private set;}
    public int LastStrikeRotor {get; private set;} = -1;
    public float Airspeed { get { return (body.velocity-windVelocity).magnitude; } }
    const float DiscRadius=.0635f;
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
    public const float MaxMotorSpeed = 2200f;
    public float StaticThrustCoefficient { get { return layout.k*(aero.enableAerodynamics?aero.inflowShielding:1f); } }
    public float InflowSpeedLoss
    {
        get
        {
            if (!aero.enableAerodynamics) return 0f;
            float axial=Mathf.Max(0f,Vector3.Dot(body.velocity-windVelocity,transform.up));
            return aero.inflowLoss*axial/DiscRadius;
        }
    }
    public float GameThrust(float omega,float loss)
    {
        return StaticThrustCoefficient*omega*Mathf.Max(0f,omega-loss);
    }
    public const float ReactionArm = .012f;
    private readonly List<UnityEngine.Object> generated=new List<UnityEngine.Object>();
    public static Vector3 V(float[] a) {return new Vector3(a[0],a[1],a[2]);}
    private Transform Child(string label,Transform parent) {
        var t=new GameObject(label).transform;t.SetParent(parent,false);return t;
    }
    public void Construct(Action<Mesh,string> storeMesh=null,Action<Material,string> storeMaterial=null) {
        layout=JsonUtility.FromJson<Layout>(layoutData.text);body=GetComponent<Rigidbody>();
        if(useLayoutAerodynamics && layout.aerodynamics!=null && layout.aerodynamics.airDensity>0f) aero=layout.aerodynamics;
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
            foreach(var hull in layout.collisions){
                var t=Child(hull.name+" collision",hull.cameraMount?cameraPivot:transform);
                t.localPosition=V(hull.center);t.localRotation=Quaternion.Euler(hull.pitchDegrees,0,0);
                if(!RoundHull(hull.name)) t.gameObject.AddComponent<BoxCollider>().size=V(hull.size);
            }
            var cameraNode=Child("FPV",cameraPivot);
            fpv=cameraNode.gameObject.AddComponent<Camera>();fpv.enabled=false;fpv.nearClipPlane=.0005f;fpv.farClipPlane=200;
            fpv.aspect=4f/3;fpv.fieldOfView=Camera.HorizontalToVerticalFieldOfView(123,fpv.aspect);
        }
        ConfigureColliders(storeMesh);
        fpv.transform.localPosition=V(layout.cameraOffset);
        fpv.transform.localRotation=Quaternion.identity;
        SetCameraPitch(cameraPitchDeg);
        body.centerOfMass=V(layout.com);
        body.inertiaTensor=V(layout.principal);
        body.inertiaTensorRotation=Quaternion.LookRotation(V(layout.principalForward),V(layout.principalUp));
    }
    static bool RoundHull(string n){return n=="barrel" || n=="shoulder" || n=="nose" || n=="tip";}
    void ConfigureColliders(Action<Mesh,string> storeMesh)
    {
        foreach(var h in layout.collisions)
        {
            if(!RoundHull(h.name)) continue;
            var t=transform.Find(h.name+" collision");
            var cap=t.GetComponent<CapsuleCollider>();
            if(cap==null)cap=t.gameObject.AddComponent<CapsuleCollider>();
            cap.direction=1;cap.radius=h.size[0]*.5f;cap.height=Mathf.Max(h.size[0],h.size[1]);
            var legacy=t.GetComponent<BoxCollider>();
            if(legacy!=null)legacy.enabled=false;
        }
        Mesh mesh=null;
        for(int i=0;i<4;i++){
            var disc=rotorHubs[i].GetComponent<MeshCollider>();
            if(disc==null)disc=rotorHubs[i].gameObject.AddComponent<MeshCollider>();
            disc.convex=true;
            if(disc.sharedMesh==null){
                if(mesh==null){
                    mesh=DiscMesh();
                    if(storeMesh!=null)storeMesh(mesh,mesh.name);else generated.Add(mesh);
                }
                disc.sharedMesh=mesh;
            }
            disc.contactOffset=.001f;discs[i]=disc;
        }
    }
    static Mesh DiscMesh()
    {
        const int n=24;var verts=new Vector3[2*n+2];var triangles=new List<int>(12*n);
        verts[2*n]=Vector3.down*.003f;verts[2*n+1]=Vector3.up*.003f;
        for(int i=0;i<n;i++){
            float a=i*2f*Mathf.PI/n;
            var rim=new Vector3(Mathf.Cos(a)*DiscRadius,0,Mathf.Sin(a)*DiscRadius);
            verts[i]=rim+verts[2*n];verts[n+i]=rim+verts[2*n+1];
            int j=(i+1)%n;
            triangles.AddRange(new[]{2*n,i,j,2*n+1,n+j,n+i,i,n+i,n+j,i,n+j,j});
        }
        var mesh=new Mesh{name="RotorDiscCollision"};mesh.vertices=verts;mesh.SetTriangles(triangles,0);mesh.RecalculateBounds();return mesh;
    }
    void OnCollisionEnter(Collision contact){CheckStrike(contact);}
    void OnCollisionStay(Collision contact){CheckStrike(contact);}
    void CheckStrike(Collision contact)
    {
        float speed=contact.relativeVelocity.magnitude;
        if(speed<=1.5f)return;
        for(int j=0;j<contact.contactCount;j++){
            var point=contact.GetContact(j);
            for(int i=0;i<4;i++){
                if(propStruck[i] || (discs[i]!=point.thisCollider && discs[i]!=point.otherCollider)) continue;
                propStruck[i]=true;speeds[i]=motorThrust[i]=0;LastStrikeRotor=i;LastStrikeSpeed=speed;
            }
        }
    }
    public void ResetDamage(){Array.Clear(propStruck,0,4);LastStrikeSpeed=0;LastStrikeRotor=-1;}
    void Awake(){if(speedCommand==null || speedCommand.Length!=4)speedCommand=new float[4];Construct();}
    public void ResetMotors(){Array.Clear(speedCommand,0,speedCommand.Length);Array.Clear(speeds,0,speeds.Length);Array.Clear(motorThrust,0,4);}
    void OnDestroy(){foreach(var resource in generated){if(Application.isPlaying)Destroy(resource);else DestroyImmediate(resource);}}
    void LateUpdate(){SetCameraPitch(cameraPitchDeg);}
    void FixedUpdate(){ StepMotors(Time.fixedDeltaTime); }
    // The virtual controller and PhysX sample the same game-world air load.
    public Vector3 AirForceAtPressureCentre(out Vector3 cp)
    {
        cp=transform.TransformPoint(aero.localCP);
        if (!aero.enableAerodynamics) return Vector3.zero;
        Vector3 v=transform.InverseTransformDirection(body.GetPointVelocity(cp)-windVelocity);
        Vector3 lateral=new Vector3(v.x,0,v.z);
        Vector3 drag=-.5f*aero.airDensity*(Vector3.up*(aero.axialCd*aero.axialArea*Mathf.Abs(v.y)*v.y)
                    +aero.sideCd*aero.sideArea*lateral.magnitude*lateral);
        Vector3 direction=v.normalized;
        Vector3 normal=Vector3.up-direction*direction.y;
        Vector3 lift=aero.airDensity*aero.sideArea*aero.normalLift*v.sqrMagnitude*direction.y*normal;
        return transform.TransformDirection(drag+lift);
    }
    public void StepMotors(float dt){
        float loss=InflowSpeedLoss;
        if(aero.enableAerodynamics){
            Vector3 airForce=AirForceAtPressureCentre(out Vector3 cp);
            body.AddForceAtPosition(airForce,cp,ForceMode.Force);
            body.AddForce(-aero.gameLinearDamping*(body.velocity-windVelocity),ForceMode.Force);
            body.AddTorque(-aero.angularDamping*body.angularVelocity,ForceMode.Force);
        }
        for(int i=0;i<4;i++){
            if(propStruck[i]){speeds[i]=motorThrust[i]=0;continue;}
            float desired=Mathf.Clamp(speedCommand[i],0,MaxMotorSpeed);
            float timeConstant = desired > speeds[i] ? .02f : .04f;
            speeds[i]=Mathf.Lerp(speeds[i],desired,1-Mathf.Exp(-dt/timeConstant));
            float thrust=GameThrust(speeds[i],loss),sign=(i%2==0)?1:-1;
            motorThrust[i]=thrust;
            body.AddForceAtPosition(transform.up*thrust,rotorHubs[i].position,ForceMode.Force);
            // Positive Unity yaw is clockwise when seen from above.
            body.AddTorque(transform.up*(sign*ReactionArm*thrust),ForceMode.Force);
            rotorHubs[i].Rotate(Vector3.up,-sign*speeds[i]*Mathf.Rad2Deg*dt/10f,Space.Self);
        }
    }
}
