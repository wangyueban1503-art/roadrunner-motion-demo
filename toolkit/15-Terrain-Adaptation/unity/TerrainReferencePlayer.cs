using System;
using UnityEngine;
using Mujoco;
[Serializable] public class TerrainReferenceFrame { public float t;public double[] q;public double[] v;public double[] a;public double[] wheelWorld;public bool[] contact;public string phase; }
[Serializable] public class TerrainReferenceClip { public string id;public string scene;public TerrainReferenceFrame[] frames; }
public class TerrainReferencePlayer : MonoBehaviour {
 public TextAsset trajectory;public bool playing=true;public bool loop=false;public float time;public string validation="KINEMATIC REFERENCE — NOT VERIFIED DYNAMIC BALANCE";
 TerrainReferenceClip clip;MjScene engine;
 public unsafe void Initialize(){clip=JsonUtility.FromJson<TerrainReferenceClip>(trajectory.text);engine=MjScene.Instance;engine.CreateScene();engine.enabled=false;Apply(0);}
 void Start(){if(clip==null)Initialize();}
 void Update(){if(playing&&clip!=null){time+=Time.deltaTime;if(time>clip.frames[clip.frames.Length-1].t){if(loop)time=0;else{time=clip.frames[clip.frames.Length-1].t;playing=false;}}Apply(time);}}
 public unsafe void Apply(float t){if(clip==null)return;int j=Array.FindLastIndex(clip.frames,f=>f.t<=t);j=Mathf.Clamp(j,0,clip.frames.Length-2);var a=clip.frames[j];var b=clip.frames[j+1];double u=Mathf.Clamp01((t-a.t)/(b.t-a.t));for(int k=0;k<16;k++){double h=b.t-a.t;engine.Data->qpos[k]=(2*u*u*u-3*u*u+1)*a.q[k]+(u*u*u-2*u*u+u)*h*a.v[k]+(-2*u*u*u+3*u*u)*b.q[k]+(u*u*u-u*u)*h*b.v[k];}MujocoLib.mj_forward(engine.Model,engine.Data);engine.SyncUnityToMjState();}
 public unsafe void Release(){if(engine!=null)engine.DestroyScene();engine=null;clip=null;}
 void OnDestroy(){Release();}
}
