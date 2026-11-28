using UnityEngine;

public sealed class RF02BenchScene : MonoBehaviour
{
    public RF02Vehicle vehiclePrefab;
    [Tooltip("Hold the nose level to inspect the ground-to-forward camera travel.")]
    public bool horizontalCameraStand;

    public RF02Vehicle Vehicle { get; private set; }
    public Camera Observer { get; private set; }
    public bool InFpv { get; private set; }
    public RF02FlightController Controller { get; private set; }
    [Tooltip("Disable when a script supplies SetStickInput.")]
    public bool playerInput = true;
    bool gamepad;

    Rigidbody body;
    readonly RaycastHit[] groundHits=new RaycastHit[24];
    Texture2D checker;
    Material floorMaterial;
    Vector3 chaseVelocity;
    Vector3 initialPosition;
    Quaternion initialRotation;
    float originalStep;
    bool changedStep;
    const float CameraRate = 60f;

    void Start() { Initialize(); }

    public void Initialize()
    {
        if (Vehicle != null) return;
        if (vehiclePrefab == null) throw new System.InvalidOperationException("Assign the RF-02 vehicle prefab.");

        var ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
        ground.name = "Test floor";
        ground.transform.SetParent(transform, true);
        ground.transform.position = Vector3.down * .05f;
        float side = horizontalCameraStand ? 10f : 480f;
        ground.transform.localScale = new Vector3(side, .1f, side);
        if (!horizontalCameraStand){
            MakeCheckerboard(ground.GetComponent<Renderer>(), side);
            MakeCourse();
        }
        Observer = Child("Bench camera").AddComponent<Camera>();
        Observer.nearClipPlane = .01f;
        Observer.tag = "MainCamera";
        var sun = Child("Key light").AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.transform.rotation = Quaternion.Euler(42, -32, 0);
        if (!horizontalCameraStand)
        {
            var fill = Child("Rim light").AddComponent<Light>();
            fill.type = LightType.Directional;
            fill.intensity = .5f;
            fill.color = new Color(.82f, .9f, 1f);
            fill.transform.rotation = Quaternion.Euler(22, 145, 0);
        }
        RenderSettings.ambientLight = Color.gray;
        initialPosition = Vector3.up * (horizontalCameraStand ? .58f : .015f);
        initialRotation = horizontalCameraStand ? Quaternion.Euler(90, 0, 0) : Quaternion.identity;
        Vehicle = Instantiate(vehiclePrefab, initialPosition, initialRotation, transform);
        Vehicle.name = "RF-02";
        if (Vehicle.fpv == null) Vehicle.Construct();
        body = Vehicle.GetComponent<Rigidbody>();
        if (horizontalCameraStand)
        {
            body.isKinematic = true;
            Observer.transform.position = new Vector3(.65f, .85f, .65f);
            Observer.transform.LookAt(initialPosition + Vector3.forward * .16f);
        }
        else
        {
            Controller = Vehicle.GetComponent<RF02FlightController>();
            if (Controller == null) Controller = Vehicle.gameObject.AddComponent<RF02FlightController>();
            originalStep = Time.fixedDeltaTime;
            if (originalStep > .005f) { Time.fixedDeltaTime = .005f; changedStep = true; }
            UpdateChase(true);
        }
    }

    GameObject Child(string label)
    {
        var obj = new GameObject(label);
        obj.transform.SetParent(transform, false);
        return obj;
    }

    void MakeCheckerboard(Renderer target, float side)
    {
        checker = new Texture2D(2, 2, TextureFormat.RGB24, false);
        checker.name = "One metre squares";
        checker.wrapMode = TextureWrapMode.Repeat;
        checker.filterMode = FilterMode.Point;
        var dark = new Color(.41f,.46f,.50f);
        var light = new Color(.62f,.66f,.68f);
        checker.SetPixels(new[] { dark, light, light, dark });
        checker.Apply();
        floorMaterial = new Material(Shader.Find("Standard"));
        floorMaterial.mainTexture = checker;
        floorMaterial.mainTextureScale = Vector2.one * (side / 2f);
        target.sharedMaterial = floorMaterial;
    }

    public void SetFpv(bool enabled)
    {
        if (horizontalCameraStand || Vehicle == null) return;
        InFpv = enabled;
        Vehicle.fpv.enabled = enabled;
        Observer.enabled = !enabled;
        if (!enabled) UpdateChase(true);
    }

    public void ResetBenchPose()
    {
        if (horizontalCameraStand || Vehicle == null) return;
        body.position = initialPosition;
        body.rotation = initialRotation;
        body.velocity = Vector3.zero;
        body.angularVelocity = Vector3.zero;
        Controller.SetArmed(false);
        Vehicle.ResetMotors();
        Vehicle.ResetDamage();
        Vehicle.SetCameraPitch(vehiclePrefab.cameraPitchDeg);
        Physics.SyncTransforms();
        UpdateChase(true);
    }

    void Update()
    {
        if (horizontalCameraStand || Vehicle == null || !playerInput) return;
        bool padArm=Input.GetKeyDown(KeyCode.JoystickButton7);
        if (padArm || Input.GetKeyDown(KeyCode.Space)) {gamepad=padArm;Controller.SetArmed(!Controller.Armed);}
        if (Input.GetKeyDown(KeyCode.M) || Input.GetKeyDown(KeyCode.JoystickButton3))
            Controller.SetMode(Controller.Mode==RF02FlightController.FlightMode.Angle ? RF02FlightController.FlightMode.Acro : RF02FlightController.FlightMode.Angle);
        if (Input.GetKeyDown(KeyCode.V) || Input.GetKeyDown(KeyCode.JoystickButton2)) SetFpv(!InFpv);
        if (Input.GetKeyDown(KeyCode.R) || Input.GetKeyDown(KeyCode.JoystickButton6)) ResetBenchPose();
        int direction = Pair(KeyCode.E,KeyCode.Q)+Pair(KeyCode.JoystickButton9,KeyCode.JoystickButton8);
        if (direction != 0) Vehicle.SetCameraPitch(Vehicle.cameraPitchDeg + direction * CameraRate * Time.deltaTime);
        if (!Controller.Armed) return;
        float vertical=gamepad ? Pair(KeyCode.JoystickButton0,KeyCode.JoystickButton1) : Pair(KeyCode.W,KeyCode.S);
        float roll=gamepad ? Input.GetAxisRaw("Horizontal") : Pair(KeyCode.RightArrow,KeyCode.LeftArrow);
        float pitch=gamepad ? Input.GetAxisRaw("Vertical") : Pair(KeyCode.UpArrow,KeyCode.DownArrow);
        float yaw=gamepad ? Pair(KeyCode.JoystickButton5,KeyCode.JoystickButton4) : Pair(KeyCode.D,KeyCode.A);
        Controller.SetPlayerInput(vertical,roll,pitch,yaw,Time.deltaTime,Input.GetKeyDown(KeyCode.H));
    }
    static int Pair(KeyCode positive,KeyCode negative) {return (Input.GetKey(positive)?1:0)-(Input.GetKey(negative)?1:0);}

    void Mark(Transform parent,string label,Vector3 center,Vector3 size,Color color,bool solid)
    {
        var o=GameObject.CreatePrimitive(PrimitiveType.Cube);
        o.name=label;o.transform.SetParent(parent,false);o.transform.localPosition=center;o.transform.localScale=size;
        o.GetComponent<Collider>().enabled=solid;
        var tint=new MaterialPropertyBlock();tint.SetColor("_Color",color);o.GetComponent<Renderer>().SetPropertyBlock(tint);
    }
    void MakeCourse()
    {
        Transform pad=Child("Takeoff pad and metre scale").transform;
        Color white=new Color(.91f,.94f,.93f),orange=new Color(.96f,.38f,.12f);
        Mark(pad,"Pad",Vector3.up*.001f,new Vector3(2,.002f,2),new Color(.23f,.30f,.33f),false);
        for(int i=-4;i<=4;i++){
            Mark(pad,"Scale",new Vector3(i*.25f,.003f,-.9f),new Vector3(.018f,.002f,i%4==0?.16f:.08f),white,false);
        }
        Mark(pad,"H left",new Vector3(-.18f,.003f,0),new Vector3(.07f,.002f,.55f),white,false);
        Mark(pad,"H right",new Vector3(.18f,.003f,0),new Vector3(.07f,.002f,.55f),white,false);
        Mark(pad,"H centre",Vector3.up*.003f,new Vector3(.36f,.002f,.07f),white,false);
        Mark(pad,"Test ledge",new Vector3(-3,.12f,3),new Vector3(1.4f,.24f,1.4f),orange,true);
        Vector3[] route={new Vector3(5,1.4f,7),new Vector3(9,2.2f,15),new Vector3(14,4f,21),new Vector3(20,3f,17),new Vector3(17,1.7f,9)};
        for(int i=0;i<route.Length;i++){
            var gate=Child("Gate "+(i+1)).transform;gate.position=route[i];
            var inbound=route[i]-(i==0?Vector3.zero:route[i-1]);inbound.y=0;
            gate.rotation=Quaternion.LookRotation(inbound);
            for(int sign=-1;sign<=1;sign+=2){
                Mark(gate,"Post",Vector3.right*(sign*1.05f),new Vector3(.09f,1.8f,.1f),orange,true);
                Mark(gate,"Rail",Vector3.up*(sign*.90f),new Vector3(2.18f,.09f,.1f),white,true);
            }
        }
    }

    void UpdateChase(bool snap)
    {
        Vector3 fwd = Vector3.ProjectOnPlane(body.rotation * Vector3.forward, Vector3.up);
        if (fwd.sqrMagnitude < .001f)
            fwd = Vector3.Cross(body.rotation * Vector3.right, Vector3.up);
        Vector3 target = body.worldCenterOfMass;
        Vector3 destination = target - fwd.normalized * .95f + Vector3.up * .37f;
        var eye = Observer.transform;
        if (snap) { eye.position = destination; chaseVelocity = Vector3.zero; }
        else eye.position = Vector3.SmoothDamp(eye.position, destination, ref chaseVelocity, .12f);
        if ((target - eye.position).sqrMagnitude > .00001f) eye.LookAt(target, Vector3.up);
    }

    void LateUpdate()
    {
        if (!horizontalCameraStand && !InFpv && Vehicle != null) UpdateChase(false);
    }

    public bool TryGroundHeight(out float metres)
    {
        int count=Physics.RaycastNonAlloc(body.worldCenterOfMass,Vector3.down,groundHits,1000f,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore);
        metres=float.PositiveInfinity;
        for(int i=0;i<count;i++)
            if(groundHits[i].rigidbody!=body)metres=Mathf.Min(metres,groundHits[i].distance);
        return !float.IsInfinity(metres);
    }

    void OnGUI()
    {
        if (horizontalCameraStand || Vehicle == null) return;
        float height;
        string agl = TryGroundHeight(out height) ? height.ToString("F2") + " m" : "—";
        string view = InFpv ? "FPV" : "CHASE";
        GUILayout.BeginArea(new Rect(12,12,410,235), GUI.skin.box);
        GUILayout.Label(view+"   |   "+Controller.Mode.ToString().ToUpperInvariant()+"   |   "+
                        (Controller.Armed?"ARMED":"DISARMED")+"   |   Throttle "+(100*Controller.Throttle).ToString("F0")+"%");
        GUILayout.Label("Airspeed  " + Vehicle.Airspeed.ToString("F2") + " m/s    AGL (CoM)  " + agl);
        GUILayout.Label("Body tilt  " + Vector3.Angle(Vehicle.transform.up,Vector3.up).ToString("F1") +
                        "°    Camera  " + Vehicle.cameraPitchDeg.ToString("F1") + "°");
        GUILayout.Label("V  View     Q / E  Camera tilt     R  Reset");
        bool angle=Controller.Mode==RF02FlightController.FlightMode.Angle;
        GUILayout.Label(gamepad ? "Start: arm   Stick: roll/pitch   LB/RB: yaw" :
                        "Space: arm   Arrows: roll/pitch   A/D: yaw");
        string verticalKeys=gamepad ? "A / B" : "W / S";
        GUILayout.Label(verticalKeys+(angle ? ": climb / descend; release to hold height" : ": increase / decrease throttle"));
        if(angle && Controller.Armed && playerInput)
            GUILayout.Label(Controller.ClimbInput>0 ? "CLIMB" : Controller.ClimbInput<0 ? "DESCEND" : "ALT HOLD");
        GUILayout.Label("M / Y: mode");
        if(Vehicle.LastStrikeRotor>=0)GUILayout.Label("PROP STRIKE - Press R to Reset");
        GUILayout.EndArea();
    }

    void OnDestroy()
    {
        if (changedStep && Mathf.Approximately(Time.fixedDeltaTime,.005f)) Time.fixedDeltaTime = originalStep;
        Release(floorMaterial);
        Release(checker);
    }

    static void Release(Object resource)
    {
        if (resource == null) return;
        if (Application.isPlaying) Destroy(resource); else DestroyImmediate(resource);
    }
}
