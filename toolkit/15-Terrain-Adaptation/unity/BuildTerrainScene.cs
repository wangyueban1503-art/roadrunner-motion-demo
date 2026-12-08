using System;
using System.IO;
using System.Collections.Generic;
using UnityEngine;
using UnityEditor;
using UnityEditor.SceneManagement;
using Mujoco;
[Serializable] public class TerrainMeshRecord {public string name;public float[] vertices;public int[] indices;public int color;}
[Serializable] public class SharedTerrainRecord {public string id;public int n;public float extent;public float[] grid;public TerrainMeshRecord[] meshes;}
public static class BuildTerrainScene {
 [MenuItem("Robot Motion/Build sourced terrain previews")]
 public static unsafe void Build(){
  PlayerSettings.allowUnsafeCode=true;Directory.CreateDirectory("Assets/Scenes");Directory.CreateDirectory("Assets/TerrainMeshes");var reports=new List<string>();
  foreach(string id in new[]{"stairs-up","stairs-down","forest-slope","sidewalk-ramp"}){
   var scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
   var clipAsset=AssetDatabase.LoadAssetAtPath<TextAsset>("Assets/Resources/Terrain/"+id+".json");if(clipAsset==null)throw new Exception("Missing reference "+id);var clip=JsonUtility.FromJson<TerrainReferenceClip>(clipAsset.text);
   var data=JsonUtility.FromJson<SharedTerrainRecord>(File.ReadAllText("Assets/Resources/Terrain/"+clip.scene+".json"));
   var terrainRoot=new GameObject("Original teammate terrain - "+clip.scene);
   int colliderCount=0;
   foreach(var r in data.meshes){if(r.vertices.Length/3>65000)continue;var mesh=new Mesh();mesh.name=r.name;var verts=new Vector3[r.vertices.Length/3];for(int i=0;i<verts.Length;i++)verts[i]=new Vector3(r.vertices[i*3],r.vertices[i*3+1],-r.vertices[i*3+2]);mesh.vertices=verts;for(int k=0;k<r.indices.Length;k+=3){int tmp=r.indices[k+1];r.indices[k+1]=r.indices[k+2];r.indices[k+2]=tmp;}mesh.triangles=r.indices;mesh.RecalculateNormals();mesh.RecalculateBounds();string meshPath="Assets/TerrainMeshes/"+id+"-"+colliderCount+".asset";AssetDatabase.CreateAsset(mesh,meshPath);var o=new GameObject(r.name);o.transform.SetParent(terrainRoot.transform);o.AddComponent<MeshFilter>().sharedMesh=mesh;var mat=new Material(Shader.Find("Standard"));mat.color=new Color(((r.color>>16)&255)/255f,((r.color>>8)&255)/255f,(r.color&255)/255f);AssetDatabase.CreateAsset(mat,"Assets/TerrainMeshes/"+id+"-"+colliderCount+".mat");o.AddComponent<MeshRenderer>().sharedMaterial=mat;o.AddComponent<MeshCollider>().sharedMesh=mesh;colliderCount++;}
   string generated="Assets/Local/MjImports/RoadrunnerTerrain-"+id;if(!Path.GetFullPath(generated).StartsWith(Path.GetFullPath("Assets/Local/MjImports/")))throw new Exception("Generated path out of workspace");AssetDatabase.DeleteAsset(generated);
   new MjImporterWithAssets().ImportString(File.ReadAllText("Assets/Robot/Roadrunner-Unity.xml"),"RoadrunnerTerrain-"+id,Path.GetFullPath("Assets/Robot/Roadrunner-Unity.xml"));var player=new GameObject("Sourced robot terrain reference").AddComponent<TerrainReferencePlayer>();player.trajectory=clipAsset;player.playing=true;
   var camera=new GameObject("Camera").AddComponent<Camera>();camera.tag="MainCamera";var q=clip.frames[0].q;camera.transform.position=new Vector3((float)q[0]+1.4f,1.1f,(float)q[1]-1.6f);camera.transform.LookAt(new Vector3((float)q[0],.25f,(float)q[1]));camera.backgroundColor=new Color(.77f,.84f,.87f);camera.clearFlags=CameraClearFlags.SolidColor;var sun=new GameObject("Sun").AddComponent<Light>();sun.type=LightType.Directional;sun.intensity=1.3f;sun.transform.rotation=Quaternion.Euler(40,-30,0);RenderSettings.ambientLight=new Color(.65f,.65f,.65f);
   EditorSceneManager.SaveScene(scene,"Assets/Scenes/"+id+".unity");AssetDatabase.SaveAssets();player.Initialize();int rays=0;double maxDifference=0,maxReference=0;int frames=0;
   for(int f=0;f<clip.frames.Length;f+=12){player.Apply(clip.frames[f].t);Physics.SyncTransforms();frames++;for(int s=0;s<2;s++){var body=GameObject.Find((s==0?"L":"R")+"_05_Wheel");if(body==null)throw new Exception("Wheel body missing");var pos=body.transform.position;var wr=clip.frames[f].wheelWorld;var expectedWheel=new Vector3((float)wr[s*3],(float)wr[s*3+2],(float)wr[s*3+1]);maxReference=Math.Max(maxReference,Vector3.Distance(pos,expectedWheel));RaycastHit[] hits=Physics.RaycastAll(new Vector3(pos.x,5,pos.z),Vector3.down,10);float top=-999;foreach(var hit in hits)if(hit.collider.transform.IsChildOf(terrainRoot.transform)&&hit.point.y<pos.y+.01f)top=Mathf.Max(top,hit.point.y);if(top> -900)rays++;}}
   // Verify the same native q -> wheel world positions in Unity, without integrating dynamics.
   var native=MjScene.Instance;foreach(string side in new[]{"L","R"}){int bi=MujocoLib.mj_name2id(native.Model,(int)MujocoLib.mjtObj.mjOBJ_BODY,side+"_05_Wheel");var body=GameObject.Find(side+"_05_Wheel");if(bi>=0&&body!=null){var actual=body.transform.position;var expected=new Vector3((float)native.Data->xpos[bi*3],(float)native.Data->xpos[bi*3+2],(float)native.Data->xpos[bi*3+1]);maxDifference=Math.Max(maxDifference,Vector3.Distance(actual,expected));}}
   reports.Add("{\"id\":\""+id+"\",\"colliders\":"+colliderCount+",\"sampledFrames\":"+frames+",\"terrainRayHits\":"+rays+",\"nativeWheelDifferenceM\":"+maxDifference.ToString("R",System.Globalization.CultureInfo.InvariantCulture)+",\"sourceWheelDifferenceM\":"+maxReference.ToString("R",System.Globalization.CultureInfo.InvariantCulture)+"}");player.Release();
  }
  File.WriteAllText("TerrainUnityCheck.json","{\"unity\":\""+Application.unityVersion+"\",\"validation\":\"Kinematic reference playback and PhysX terrain queries; not force-driven balance\",\"cases\":["+string.Join(",",reports)+"]}");Debug.Log("TERRAIN_REFERENCE_CHECK complete");
 }
}
