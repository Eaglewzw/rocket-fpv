using System.IO;
using System;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public static class RF02Bench
{
    const string Dir="Assets/RF02/";
    [MenuItem("Tools/RF02/Build prefab and bench scene")]
    public static void BuildAndCheck(){
        if(!Application.isBatchMode && !EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo())return;
        const string baked=Dir+"Baked/";
        Directory.CreateDirectory(baked);AssetDatabase.Refresh();
        var scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        var obj=new GameObject("RF-02");var vehicle=obj.AddComponent<RF02Vehicle>();
        vehicle.layoutData=AssetDatabase.LoadAssetAtPath<TextAsset>(Dir+"Layout.json");
        vehicle.geometryData=AssetDatabase.LoadAssetAtPath<TextAsset>(Dir+"Geometry.bytes");
        if(vehicle.layoutData==null||vehicle.geometryData==null)throw new IOException("RF-02 CAD data missing");
        vehicle.Construct((m,n)=>Store(m,baked+n+".asset"),(m,n)=>Store(m,baked+n+".mat"));
        var prefab=PrefabUtility.SaveAsPrefabAssetAndConnect(obj,baked+"RF-02-Baked.prefab",InteractionMode.AutomatedAction);
        if(prefab==null||vehicle.rotorHubs.Length!=4||obj.GetComponentsInChildren<MeshFilter>().Length<20)
            throw new InvalidDataException("Incomplete CAD visual or rotors");
        obj.transform.position=Vector3.up*.015f;
        var ground=GameObject.CreatePrimitive(PrimitiveType.Cube);ground.name="Ground";
        ground.transform.localScale=new Vector3(10,.1f,10);ground.transform.position=Vector3.down*.05f;
        var light=new GameObject("Key light").AddComponent<Light>();light.type=LightType.Directional;light.transform.rotation=Quaternion.Euler(42,-32,0);
        var camera=new GameObject("Bench camera").AddComponent<Camera>();camera.transform.position=new Vector3(.57f,.36f,.8f);
        camera.transform.LookAt(new Vector3(0,.15f,0));camera.nearClipPlane=.01f;
        RenderSettings.ambientLight=new Color(.65f,.65f,.65f);camera.tag="MainCamera";
        EditorSceneManager.SaveScene(scene,baked+"Bench.unity");AssetDatabase.SaveAssets();
        // Exercise actual PhysX integration with equal actuator inputs in free air.
        var previous=Physics.simulationMode;
        try {Physics.simulationMode=SimulationMode.Script;var body=obj.GetComponent<Rigidbody>();
            obj.transform.position=Vector3.up;Physics.SyncTransforms();float start=body.position.y;
            for(int k=0;k<8;k++){vehicle.SendMessage("FixedUpdate");Physics.Simulate(.01f);}
            if(body.position.y>=start)throw new Exception("Passive rigid body did not fall");
            body.velocity=Vector3.zero;float before=body.position.y;
            for(int i=0;i<4;i++)vehicle.speedCommand[i]=Mathf.Sqrt(body.mass*9.81f/(4*2e-6f))*1.22f;
            for(int k=0;k<22;k++){vehicle.SendMessage("FixedUpdate");Physics.Simulate(.01f);}
            if(body.position.y<=before)throw new Exception("Collective lift check failed");
            Debug.Log("RF02_BENCH_OK parts="+obj.GetComponentsInChildren<MeshFilter>().Length+" mass="+body.mass+" dy="+(body.position.y-before));
        } finally{Physics.simulationMode=previous;}
    }
    static void Store(UnityEngine.Object item,string path){
        // Existing sub-assets can be regenerated without breaking their GUIDs.
        var old=AssetDatabase.LoadMainAssetAtPath(path);
        if(old==null)AssetDatabase.CreateAsset(item,path);
        else {EditorUtility.CopySerialized(item,old);EditorUtility.SetDirty(old);AssetDatabase.SaveAssets();AssetDatabase.CreateAsset(item,path);}
    }
}
