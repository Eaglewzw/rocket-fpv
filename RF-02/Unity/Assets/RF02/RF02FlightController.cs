using System;
using UnityEngine;

[DefaultExecutionOrder(-50), DisallowMultipleComponent, RequireComponent(typeof(RF02Vehicle))]
public sealed class RF02FlightController : MonoBehaviour
{
    public enum FlightMode { Angle, Acro }
    public FlightMode Mode { get; private set; }
    public bool Armed { get; private set; }
    public float Throttle { get; private set; }
    public Vector3 RateCommand { get; private set; }  // Rigidbody local axes, rad/s
    public bool Limited { get; private set; }
    [Range(5,80)] public float maxAngle = 60f;
    [Range(30,600)] public float rollPitchRate = 360f;
    [Range(30,480)] public float yawRate = 240f;
    [Range(0,.9f)] public float expo = .25f;
    [Min(0)] public float idleSpeed = 180f;
    public bool hoverAssist = true;
    [Tooltip("Vertical speed for the Angle player controls, in scene metres per second.")]
    [Min(.1f)] public float playerVerticalSpeed = 1.2f;
    public float ClimbInput { get; private set; }

    RF02Vehicle vehicle;
    Rigidbody body;
    Vector3 sticks, integral, lastRate, derivative;
    readonly float[] differential = new float[4];
    bool rateReady, holding, hasHeading, playerAltitude;
    Vector3 heading;
    float holdY;
    public float HoverThrottle { get {
        Bind();
        return body.mass * Physics.gravity.magnitude / (4f * MaxThrust);
    } }
    float MaxThrust { get {return vehicle.StaticThrustCoefficient*RF02Vehicle.MaxMotorSpeed*RF02Vehicle.MaxMotorSpeed;} }

    void Bind()
    {
        if (vehicle != null) return;
        vehicle=GetComponent<RF02Vehicle>(); body=GetComponent<Rigidbody>();
    }
    void ClearFeedback()
    {
        integral=lastRate=derivative=RateCommand=Vector3.zero;
        rateReady=holding=Limited=hasHeading=playerAltitude=false;
        ClimbInput=0f;
    }
    public void SetMode(FlightMode mode)
    {
        if (mode==Mode) return;
        Mode=mode; ClearFeedback();
    }
    public void SetArmed(bool armed)
    {
        Bind();
        if (Armed!=armed) ClearFeedback();
        Armed=armed;
        if(!armed) { Throttle=0f; sticks=Vector3.zero; Array.Clear(vehicle.speedCommand,0,4); }
    }
    void OnDisable() { SetArmed(false); }
    public void SetStickInput(float throttle01,float roll,float pitch,float yaw)
    {
        playerAltitude=false;
        ClimbInput=0f;
        Throttle=Mathf.Clamp01(throttle01);
        SetAxes(roll,pitch,yaw);
    }
    void SetAxes(float roll,float pitch,float yaw)
    {
        sticks=new Vector3(Mathf.Clamp(pitch,-1,1),Mathf.Clamp(yaw,-1,1),-Mathf.Clamp(roll,-1,1));
    }
    public void SetPlayerInput(float vertical,float roll,float pitch,float yaw,float frameSeconds,bool hoverPreset=false)
    {
        if (!Armed) return;
        vertical=Mathf.Clamp(vertical,-1f,1f);
        if (Mode==FlightMode.Acro)
        {
            float throttle=hoverPreset ? HoverThrottle : Throttle+.24f*vertical*frameSeconds;
            SetStickInput(throttle,roll,pitch,yaw);
            return;
        }
        Bind();
        if (!playerAltitude || (vertical==0f && ClimbInput!=0f))
            holdY=body.worldCenterOfMass.y;
        playerAltitude=true;
        ClimbInput=vertical;
        SetAxes(roll,pitch,yaw);
    }
    float Shape(float input) { return Mathf.Lerp(input,input*input*input,expo); }
    float SpeedForThrust(float force,float loss,float minimum)
    {
        if (force<=0f) return minimum;
        float halfLoss=.5f*loss;
        float omega=halfLoss+Mathf.Sqrt(halfLoss*halfLoss+force/vehicle.StaticThrustCoefficient);
        return Mathf.Clamp(omega,minimum,RF02Vehicle.MaxMotorSpeed);
    }
    void FixedUpdate(){Step(Time.fixedDeltaTime);}
    public void Step(float dt)
    {
        Bind();
        if(!isActiveAndEnabled || dt<=0) return;
        if(!Armed) { Array.Clear(vehicle.speedCommand,0,4); return; }
        Quaternion rotation=body.rotation;
        Vector3 rate=Quaternion.Inverse(rotation)*body.angularVelocity;
        Vector3 target=new Vector3(Shape(sticks.x)*rollPitchRate,Shape(sticks.y)*yawRate,Shape(sticks.z)*rollPitchRate)*Mathf.Deg2Rad;
        if(Mode==FlightMode.Angle)
        {
            if (!hasHeading)
            {
                heading=Vector3.ProjectOnPlane(rotation*Vector3.forward,Vector3.up);
                if(heading.sqrMagnitude<.001f) heading=Vector3.Cross(rotation*Vector3.right,Vector3.up);
                heading.Normalize();
                hasHeading=true;
            }
            float yawRateInput=target.y;
            heading=Quaternion.AngleAxis(yawRateInput*Mathf.Rad2Deg*dt,Vector3.up)*heading;
            Vector3 right=Vector3.Cross(Vector3.up,heading);
            Vector3 tilt=Vector3.ClampMagnitude(heading*sticks.x-right*sticks.z,1f);
            float angle=maxAngle*Mathf.Deg2Rad*tilt.magnitude;
            Vector3 desiredUp=Vector3.up*Mathf.Cos(angle)+tilt.normalized*Mathf.Sin(angle);
            Vector3 axis=Vector3.Cross(rotation*Vector3.up,desiredUp);
            float separation=Mathf.Atan2(axis.magnitude,Vector3.Dot(rotation*Vector3.up,desiredUp));
            if(axis.sqrMagnitude<1e-10f && separation>3f) axis=rotation*Vector3.right;
            Vector3 tiltRate=Quaternion.Inverse(rotation)*(axis.normalized*Mathf.Min(7f*separation,rollPitchRate*Mathf.Deg2Rad));
            // The horizon heading follows the player's yaw stick, including during a bank.
            Vector3 desiredForward=Vector3.ProjectOnPlane(heading,desiredUp).normalized;
            Quaternion levelUp=Quaternion.FromToRotation(rotation*Vector3.up,desiredUp);
            float twist=Vector3.SignedAngle(levelUp*(rotation*Vector3.forward),desiredForward,desiredUp)*Mathf.Deg2Rad;
            target=tiltRate+Vector3.up*Mathf.Clamp(twist*5f,-yawRate*Mathf.Deg2Rad,yawRate*Mathf.Deg2Rad)
                    +Quaternion.Inverse(rotation)*Vector3.up*yawRateInput;
        }
        RateCommand=target;
        Vector3 err=target-rate;
        if(rateReady)derivative=Vector3.Lerp(derivative,(rate-lastRate)/dt,1f-Mathf.Exp(-dt/.028f));
        lastRate=rate; rateReady=true;
        Vector3 accel=30f*err+16f*integral-.18f*derivative;
        // Use this Unity rigidbody's principal frame, including rotated mass properties.
        Quaternion principal=body.inertiaTensorRotation;
        Vector3 torque=principal*Vector3.Scale(body.inertiaTensor,Quaternion.Inverse(principal)*accel);
        float verticalAirForce=0f;
        if (vehicle.aero.enableAerodynamics)
        {
            var force=vehicle.AirForceAtPressureCentre(out Vector3 cp);
            torque-=Quaternion.Inverse(rotation)*Vector3.Cross(cp-body.worldCenterOfMass,force);
            verticalAirForce=force.y-vehicle.aero.gameLinearDamping*(body.velocity.y-vehicle.windVelocity.y);
        }
        float loss=vehicle.InflowSpeedLoss;
        float ceiling=vehicle.GameThrust(RF02Vehicle.MaxMotorSpeed,loss);
        float collective=vehicle.GameThrust(RF02Vehicle.MaxMotorSpeed*Mathf.Sqrt(Throttle),loss);
        bool nearHover=!playerAltitude && hoverAssist && Mode==FlightMode.Angle && Mathf.Abs(Throttle-HoverThrottle)<.007f;
        if (playerAltitude)
        {
            float desiredSpeed=ClimbInput!=0f ? playerVerticalSpeed*ClimbInput :
                Mathf.Clamp(3f*(holdY-body.worldCenterOfMass.y),-playerVerticalSpeed,playerVerticalSpeed);
            float correction=Mathf.Clamp(6f*(desiredSpeed-body.velocity.y),-8f,8f);
            float upForce=body.mass*(correction-Physics.gravity.y)-verticalAirForce;
            collective=.25f*upForce/Mathf.Max(.35f,(rotation*Vector3.up).y);
            // Keep a sensible manual starting throttle if the player switches to Acro.
            float speedFraction=SpeedForThrust(collective,loss,0f)/RF02Vehicle.MaxMotorSpeed;
            Throttle=speedFraction*speedFraction;
        }
        else if(nearHover)
        {
            if(!holding) holdY=body.position.y;
            float correction=Mathf.Clamp(7f*(holdY-body.position.y)-4.5f*body.velocity.y,-5f,5f);
            collective=(collective+.25f*body.mass*correction)/Mathf.Max(.35f,Vector3.Dot(rotation*Vector3.up,Vector3.up));
        }
        holding=nearHover;
        float armX=vehicle.rotorHubs[2].localPosition.x-vehicle.rotorHubs[0].localPosition.x;
        float armZ=vehicle.rotorHubs[1].localPosition.z-vehicle.rotorHubs[3].localPosition.z;
        Vector3 hubCenter=(vehicle.rotorHubs[0].localPosition+vehicle.rotorHubs[1].localPosition+
                           vehicle.rotorHubs[2].localPosition+vehicle.rotorHubs[3].localPosition)*.25f;
        torque-=Vector3.Cross(hubCenter-body.centerOfMass,Vector3.up*(4f*collective));
        float roll=-torque.z/armX, pitch=torque.x/armZ, yaw=torque.y/(4f*RF02Vehicle.ReactionArm);
        differential[0]=roll+yaw; differential[1]=-pitch-yaw;
        differential[2]=-roll+yaw; differential[3]=pitch-yaw;
        float lo=differential[0],hi=lo;
        for(int i=1;i<4;i++){lo=Mathf.Min(lo,differential[i]);hi=Mathf.Max(hi,differential[i]);}
        float idle=Mathf.Clamp(idleSpeed,0,RF02Vehicle.MaxMotorSpeed);
        float floor=vehicle.GameThrust(idle,loss);
        float scale=Mathf.Min(1f,(ceiling-floor)/Mathf.Max(.00001f,hi-lo));
        float baseForce=Mathf.Clamp(collective,floor-lo*scale,ceiling-hi*scale);
        Limited=scale<.9999f || Mathf.Abs(collective-baseForce)>.0001f;
        if(Throttle>.025f && !Limited) integral=Vector3.ClampMagnitude(integral+err*dt,2f);
        for(int i=0;i<4;i++)
        {
            float requested=Mathf.Max(floor,baseForce+differential[i]*scale);
            // Invert only this game's instantaneous thrust curve inside its available range.
            vehicle.speedCommand[i]=SpeedForThrust(requested,loss,idle);
        }
    }
}
