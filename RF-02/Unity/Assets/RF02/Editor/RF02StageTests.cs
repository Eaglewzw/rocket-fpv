using System;
using System.Globalization;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class RF02StageTests
{
    static void Require(bool condition, string what)
    {
        if (!condition) throw new InvalidOperationException(what);
    }

    // Independent presentation and baseline checks. This is not the closed-loop flight gate.
    public static void VerifyPresentation()
    {
        RF02Bench.BuildAndCheck();
        var previousMode = Physics.simulationMode;
        float previousStep = Time.fixedDeltaTime;
        try
        {
            Physics.simulationMode = SimulationMode.Script;
            var bench = OpenBench(false);
            var vehicle = bench.Vehicle;
            var rb = vehicle.GetComponent<Rigidbody>();
            Require(!rb.isKinematic && bench.Observer.enabled && !vehicle.fpv.enabled,"Free body and initial chase view");
            Require(Time.fixedDeltaTime <= .005001f, "Free scene timestep");
            bench.SetFpv(true);
            Require(bench.InFpv && vehicle.fpv.enabled && !bench.Observer.enabled,"FPV view");
            bench.SetFpv(false);
            Require(!bench.InFpv && !vehicle.fpv.enabled && bench.Observer.enabled,"Chase view");
            rb.position = Vector3.up * 2f;
            Physics.SyncTransforms();
            float h0,h1;
            Require(bench.TryGroundHeight(out h0),"Starting AGL");
            for(int i=0;i<20;i++)
            {
                vehicle.SendMessage("FixedUpdate");
                Physics.Simulate(.005f);
            }
            Require(bench.TryGroundHeight(out h1),"Ending AGL");
            Require(h0-h1>.045f && h0-h1<.058f && rb.velocity.y<-.9f && rb.velocity.y>-1.1f,"Unpowered free-fall");
            Debug.Log(string.Format(CultureInfo.InvariantCulture,
                "RF02_FREEFALL steps=20 dt_s=0.005 com_agl_start_m={0:F6} com_agl_end_m={1:F6} vy_m_s={2:F6}",h0,h1,rb.velocity.y));
            vehicle.speedCommand[0]=500f;
            vehicle.SetCameraPitch(17f);
            bench.ResetBenchPose();
            Require(vehicle.speedCommand[0]==0f && rb.velocity.sqrMagnitude<.000001f &&
                    Mathf.Abs(vehicle.cameraPitchDeg-bench.vehiclePrefab.cameraPitchDeg)<.001f,"Bench reset");
            var stand = OpenBench(true);
            var camera=stand.Vehicle.fpv;
            var fixture=stand.Vehicle.GetComponent<Rigidbody>();
            Require(fixture.isKinematic && stand.Observer.enabled,"Fixed camera bench");
            stand.SetFpv(true);
            Require(!camera.enabled && stand.Observer.enabled,"Stand isolation");
            stand.Vehicle.SetCameraPitch(0f);
            float down=Vector3.Dot(camera.transform.forward,Vector3.down);
            stand.Vehicle.SetCameraPitch(90f);
            float forward=Vector3.Dot(camera.transform.forward,stand.Vehicle.transform.up);
            Require(down>.9999f && forward>.9999f,"Camera endpoints");
            Debug.Log(string.Format(CultureInfo.InvariantCulture,
                "RF02_PRESENTATION_PASS chase_fpv_chase=ok reset=ok stand=kinematic down_dot={0:F6} forward_dot={1:F6}",down,forward));
        }
        finally
        {
            EditorSceneManager.OpenScene("Assets/RF02/Bench.unity");
            Physics.simulationMode=previousMode;
            Time.fixedDeltaTime=previousStep;
        }
    }

    static RF02BenchScene OpenBench(bool fixture)
    {
        EditorSceneManager.OpenScene("Assets/RF02/Bench.unity");
        var bench=UnityEngine.Object.FindObjectOfType<RF02BenchScene>();
        Require(bench!=null && bench.vehiclePrefab!=null,"Source scene and prefab reference");
        bench.horizontalCameraStand=fixture;
        bench.Initialize();
        Physics.SyncTransforms();
        return bench;
    }

    const float Dt=.005f;
    static void Simulate(RF02BenchScene b,int count)
    {
        for(int i=0;i<count;i++)
        {
            b.Controller.Step(Dt);
            b.Vehicle.StepMotors(Dt);
            Physics.Simulate(Dt);
        }
    }
    static Rigidbody StartInAir(RF02BenchScene b,float y=2f)
    {
        b.ResetBenchPose();
        var rb=b.Vehicle.GetComponent<Rigidbody>();
        rb.position=Vector3.up*y;
        rb.rotation=Quaternion.identity;
        Physics.SyncTransforms();
        b.Controller.SetMode(RF02FlightController.FlightMode.Angle);
        b.Controller.SetArmed(true);
        b.Controller.SetStickInput(b.Controller.HoverThrottle,0,0,0);
        return rb;
    }
    static void Report(string fmt,params object[] args)
    {
        Debug.Log(string.Format(CultureInfo.InvariantCulture,fmt,args));
    }
    static void CheckFlight(RF02BenchScene b)
    {
        var c=b.Controller;var rb=StartInAir(b);
        float peakTilt=0;
        for(int i=0;i<600;i++)
        {
            Simulate(b,1);
            peakTilt=Mathf.Max(peakTilt,Vector3.Angle(rb.rotation*Vector3.up,Vector3.up));
        }
        Vector3 up=rb.rotation*Vector3.up;
        float drift=Vector3.ProjectOnPlane(rb.position,Vector3.up).magnitude;
        float roll=Mathf.Atan2(up.x,up.y)*Mathf.Rad2Deg;
        float pitch=Mathf.Atan2(up.z,up.y)*Mathf.Rad2Deg;
        Report("HOVER t=3s y_m={0:F6} vy_m_s={1:F6} drift_m={2:F6} roll_deg={3:F5} pitch_deg={4:F5} peak_tilt_deg={5:F5} spin_deg_s={6:F5}",
               rb.position.y,rb.velocity.y,drift,roll,pitch,peakTilt,rb.angularVelocity.magnitude*Mathf.Rad2Deg);
        Require(peakTilt<2 && Mathf.Abs(rb.position.y-2)<.10f && Mathf.Abs(rb.velocity.y)<.10f &&
                drift<.15f && rb.angularVelocity.magnitude<.05f,"3 s hover");

        StartInAir(b);c.SetStickInput(c.HoverThrottle,.5f,0,0);Simulate(b,1);
        Require(b.Vehicle.speedCommand[0]>b.Vehicle.speedCommand[2],"Positive roll motor pair");
        Simulate(b,49);up=rb.rotation*Vector3.up;
        Report("ROLL t=.25s up_x={0:F6} tilt_right_deg={1:F4}",up.x,Mathf.Atan2(up.x,up.y)*Mathf.Rad2Deg);
        Require(up.x>.05f,"Right roll");

        StartInAir(b);c.SetStickInput(c.HoverThrottle,0,.5f,0);Simulate(b,1);
        Require(b.Vehicle.speedCommand[3]>b.Vehicle.speedCommand[1],"Positive pitch motor pair");
        Simulate(b,49);up=rb.rotation*Vector3.up;
        Report("PITCH t=.25s up_z={0:F6} tilt_forward_deg={1:F4}",up.z,Mathf.Atan2(up.z,up.y)*Mathf.Rad2Deg);
        Require(up.z>.05f,"Forward pitch");

        StartInAir(b);c.SetStickInput(c.HoverThrottle,0,0,.5f);Simulate(b,1);
        Require(b.Vehicle.speedCommand[0]>b.Vehicle.speedCommand[1] && b.Vehicle.speedCommand[2]>b.Vehicle.speedCommand[3],"Positive yaw motor pairs");
        Simulate(b,59);var nose=rb.rotation*Vector3.forward;
        float yaw=Mathf.Atan2(nose.x,nose.z)*Mathf.Rad2Deg;
        Report("YAW t=.30s clockwise_deg={0:F4}",yaw);Require(yaw>5f,"Right yaw");

        StartInAir(b);c.SetMode(RF02FlightController.FlightMode.Acro);c.SetStickInput(c.HoverThrottle,0,.5f,0);
        Simulate(b,60);float commanded=c.RateCommand.x*Mathf.Rad2Deg;
        float measured=(Quaternion.Inverse(rb.rotation)*rb.angularVelocity).x*Mathf.Rad2Deg;
        Require(commanded>30 && Mathf.Abs(measured-commanded)<.15f*commanded,"Acro pitch rate tracking");
        c.SetStickInput(c.HoverThrottle,0,0,0);Simulate(b,65);
        Quaternion settled=rb.rotation;Simulate(b,35);
        float rate=rb.angularVelocity.magnitude*Mathf.Rad2Deg, change=Quaternion.Angle(settled,rb.rotation);
        Report("ACRO demand_deg_s={0:F4} measured_at_.30s={1:F4} released_.50s_deg_s={2:F4} last_.175s_angle_change_deg={3:F4}",commanded,measured,rate,change);
        Require(rate<5 && change<2 && Vector3.Angle(rb.rotation*Vector3.up,Vector3.up)>10f,"Acro zero rate holds inclined attitude");
    }

    static void CheckPlayerAltitude(RF02BenchScene b)
    {
        b.ResetBenchPose();
        var c=b.Controller;
        var rb=b.Vehicle.GetComponent<Rigidbody>();
        c.SetMode(RF02FlightController.FlightMode.Angle);
        c.SetArmed(true);
        float padY=rb.worldCenterOfMass.y;
        c.SetPlayerInput(1,0,0,0,Dt);
        Simulate(b,400);
        float upper=rb.worldCenterOfMass.y;
        Require(upper-padY>1.5f && rb.velocity.y>.9f,"Angle climb from pad");
        c.SetPlayerInput(0,0,0,0,Dt);
        // A normal input frame keeps submitting the neutral key state. It must not move the anchor.
        for(int i=0;i<400;i++) { c.SetPlayerInput(0,0,0,0,Dt); Simulate(b,1); }
        float upperEnd=rb.worldCenterOfMass.y;
        Require(Mathf.Abs(upperEnd-upper)<.04f && Mathf.Abs(rb.velocity.y)<.06f,"Hold W release height");
        c.SetPlayerInput(-1,0,0,0,Dt);
        Simulate(b,160);
        float lower=rb.worldCenterOfMass.y;
        Require(upperEnd-lower>.55f && rb.velocity.y<-.9f,"Angle descend");
        c.SetPlayerInput(0,0,0,0,Dt);
        Simulate(b,400);
        float lowerEnd=rb.worldCenterOfMass.y;
        Require(Mathf.Abs(lowerEnd-lower)<.04f && Mathf.Abs(rb.velocity.y)<.06f,"Hold S release height");
        Report("PLAYER_ALTITUDE com_y_m pad={0:F4} W_release={1:F4} W_after_2s={2:F4} S_release={3:F4} S_after_2s={4:F4}",
               padY,upper,upperEnd,lower,lowerEnd);

        foreach (var direction in new[]{Vector3.forward,Vector3.back,Vector3.left,Vector3.right})
        {
            StartInAir(b,4f);
            c.SetPlayerInput(0,0,0,0,Dt);
            Simulate(b,300);
            Vector3 start=rb.worldCenterOfMass;
            float peak=0f;
            int steps=direction==Vector3.forward ? 1200 : 300;
            for(int i=0;i<steps;i++){
                c.SetPlayerInput(0,direction.x,direction.z,0,Dt);
                Simulate(b,1);
                peak=Mathf.Max(peak,Mathf.Abs(rb.worldCenterOfMass.y-start.y));
            }
            float travel=Vector3.Dot(rb.worldCenterOfMass-start,direction);
            Report("PLAYER_TRANSLATION x={0} z={1} t_s={2:F1} travel_m={3:F3} peak_height_change_m={4:F4}",direction.x,direction.z,steps*Dt,travel,peak);
            Require(travel>1 && peak<.15f,"Arrow travel with neutral vertical input");
        }
        c.SetMode(RF02FlightController.FlightMode.Acro);
        float manual=c.Throttle;
        c.SetPlayerInput(-1,0,0,0,.2f);
        float reduced=c.Throttle;
        c.SetPlayerInput(0,0,0,0,.2f);
        Require(reduced<manual && Mathf.Approximately(reduced,c.Throttle),"Acro keeps manual throttle on release");
    }

    public static void VerifyStage1()
    {
        VerifyPresentation();
        var old=Physics.simulationMode;float step=Time.fixedDeltaTime;
        try
        {
            Physics.simulationMode=SimulationMode.Script;Time.fixedDeltaTime=Dt;
            var bench=OpenBench(false);
            CheckFlight(bench);
            CheckPlayerAltitude(bench);
            bench.Controller.enabled=false;
            bench.Vehicle.speedCommand[0]=425;
            bench.Controller.Step(Dt);
            Require(bench.Vehicle.speedCommand[0]==425,"Disabled controller accepts external motor commands");
        }
        finally
        {
            EditorSceneManager.OpenScene("Assets/RF02/Bench.unity");
            Physics.simulationMode=old;Time.fixedDeltaTime=step;
        }
        Debug.Log("STAGE1_PASS");
    }

    static void CheckCruise(RF02BenchScene b)
    {
        var rb=StartInAir(b,25);var v=b.Vehicle;
        Require(v.aero.enableAerodynamics && Mathf.Approximately(v.aero.inflowShielding,.9f),"Default aero and inflow enabled");
        b.Controller.SetStickInput(.75f,0,1,0);
        float half=0,oneHalf=0,five=0,speed=0,lateError=0,minNoseForward=1;
        for(int i=1;i<=1200;i++){
            Simulate(b,1);
            speed=Vector3.ProjectOnPlane(rb.velocity,Vector3.up).magnitude;
            if(i==100)half=speed;
            if(i==300)oneHalf=speed;
            if(i==1000)five=speed;
            if(i>=800){
                Vector3 up=rb.rotation*Vector3.up;
                lateError=Mathf.Max(lateError,Mathf.Abs(Vector3.Angle(up,Vector3.up)-60));
                minNoseForward=Mathf.Min(minNoseForward,up.z);
            }
            if(i%200==0) Report("CRUISE_SAMPLE t_s={0} vx={1:F3} vy={2:F3} vz={3:F3} up_x={4:F3} up_y={5:F3} up_z={6:F3}", i/200,rb.velocity.x,rb.velocity.y,rb.velocity.z,(rb.rotation*Vector3.up).x,(rb.rotation*Vector3.up).y,(rb.rotation*Vector3.up).z);
        }
        float early=oneHalf-half,late=speed-five;
        float tilt=Vector3.Angle(rb.rotation*Vector3.up,Vector3.up);
        Report("CRUISE t=6s throttle=.75 target_deg=60 tilt_deg={0:F3} horizontal_m_s={1:F4} early_accel_m_s2={2:F4} last_second_accel_m_s2={3:F4} y_m={4:F3}",tilt,speed,early,late,rb.position.y);
        Report("CRUISE_WINDOW t=4..6s peak_tilt_error_deg={0:F3} min_nose_forward_z={1:F3}",lateError,minNoseForward);
        Require(Vector3.Dot(rb.velocity,Vector3.forward)>0 && lateError<5 && minNoseForward>.7f && rb.position.y>1 &&
                speed>=15 && speed<=45 && early>2 && Mathf.Abs(late)<.45f*early && Mathf.Abs(late)<3,"Six second forward response");
    }
    static Vector2 WindTrial(RF02BenchScene b,float wind)
    {
        var rb=StartInAir(b);var v=b.Vehicle;v.windVelocity=Vector3.right*wind;
        float squared=0;
        for(int i=0;i<300;i++){
            Simulate(b,1);
            float leftRight=v.speedCommand[0]-v.speedCommand[2];
            squared+=leftRight*leftRight;
        }
        return new Vector2(rb.position.x,Mathf.Sqrt(squared/300));
    }
    static void CheckWind(RF02BenchScene b)
    {
        var calm=WindTrial(b,0);var wind=WindTrial(b,10);
        b.Vehicle.windVelocity=Vector3.zero;
        Report("WIND t=1.5s wind_x=10m/s calm_x_m={0:F5} windy_x_m={1:F5} calm_pair_rms_rad_s={2:F4} windy_pair_rms_rad_s={3:F4}",calm.x,wind.x,calm.y,wind.y);
        Require(wind.x>calm.x+.05f && wind.y>calm.y+1f,"Crosswind drift and controller response");
    }

    const string Pending="RF02Stage2Collision";
    public static void VerifyStage2()
    {
        VerifyStage1();
        var old=Physics.simulationMode;float step=Time.fixedDeltaTime;
        try{
            Physics.simulationMode=SimulationMode.Script;Time.fixedDeltaTime=Dt;
            var bench=OpenBench(false);
            CheckCruise(bench);CheckWind(bench);
        }finally{
            EditorSceneManager.OpenScene("Assets/RF02/Bench.unity");
            Physics.simulationMode=old;Time.fixedDeltaTime=step;
        }
        // PhysX dispatches MonoBehaviour collision messages in Play Mode.
        SessionState.SetBool(Pending,true);
        SessionState.SetFloat(Pending+"Timeout",(float)EditorApplication.timeSinceStartup+90);
        EditorApplication.EnterPlaymode();
    }
    [InitializeOnLoadMethod] static void Subscribe()
    {
        EditorApplication.update+=FinishInPlayMode;
    }
    static void FinishInPlayMode()
    {
        if(!SessionState.GetBool(Pending,false))return;
        try{
            if(EditorApplication.timeSinceStartup>SessionState.GetFloat(Pending+"Timeout",0))throw new TimeoutException("Waiting for Play Mode physics");
            if(!EditorApplication.isPlaying || !Application.isPlaying || Time.frameCount<3)return;
            var b=UnityEngine.Object.FindObjectOfType<RF02BenchScene>();
            if(b==null || b.Controller==null)return;
            SessionState.EraseBool(Pending);
            Physics.simulationMode=SimulationMode.Script;
            b.playerInput=false;var rb=StartInAir(b,.48f);var v=b.Vehicle;
            b.Controller.enabled=false;
            rb.rotation=Quaternion.Euler(0,0,-55f);rb.velocity=Vector3.down*2.8f;
            Physics.SyncTransforms();
            float before=0;
            for(int i=0;i<4;i++)v.speedCommand[i]=600f;
            int steps=0;
            while(steps++<120 && v.LastStrikeRotor<0){
                v.StepMotors(Dt);before=v.motorThrust[0];Physics.Simulate(Dt);
            }
            int hit=v.LastStrikeRotor;
            Require(hit>=0 && before>0,"A spinning rotor must actually contact the ground");
            v.StepMotors(Dt);Physics.Simulate(Dt);
            float after=v.motorThrust[hit],impact=v.LastStrikeSpeed;
            Require(v.propStruck[hit] && after==0 && impact>1.5f,"Persistent strike cutoff");
            b.ResetBenchPose();v.speedCommand[hit]=600f;v.StepMotors(Dt);
            Require(!v.propStruck[hit] && v.motorThrust[hit]>0,"Reset restores rotor");
            Report("STRIKE rotor={0} relative_m_s={1:F4} commanded_rad_s=600 cut_thrust_N={2:F5} first_reset_step_N={3:F6}",hit,impact,after,v.motorThrust[hit]);
            Debug.Log("STAGE2_PASS");
            EditorApplication.Exit(0);
        }catch(Exception ex){
            SessionState.EraseBool(Pending);Debug.LogException(ex);EditorApplication.Exit(1);
        }
    }
}
