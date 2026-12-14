using System;
using System.IO;
using System.Collections.Generic;
using UnityEngine;
using YOPO.SIM.MultiTrack;

public static class D2Observer {
  [Serializable] public class View { public string name,path; public int width,height; public float[] p,q,target_uvz; }
  [Serializable] public class Row { public long unix_ns; public int frame; public double game_s,real_s; public float[] target_unity; public View[] views; }
  static StreamWriter writer; static double next; static bool viewerChecked;
  static string PathOf(Transform t) { string s=t.name; while(t.parent!=null){t=t.parent;s=t.name+"/"+s;}return s; }
  public static void Tick(CharacterManager manager) {
    string path=Environment.GetEnvironmentVariable("D2_OBSERVER_PATH");if(String.IsNullOrEmpty(path))return;
    if(!viewerChecked){ foreach(var c in Resources.FindObjectsOfTypeAll<Camera>()){ if(c.name=="Main Camera" && Environment.GetEnvironmentVariable("D2_DISABLE_VIEWER")=="1")c.enabled=false; }viewerChecked=true; }
    double now=Time.realtimeSinceStartupAsDouble;if(now<next)return;next=now+.1;
    if(writer==null)writer=new StreamWriter(new FileStream(path,FileMode.CreateNew,FileAccess.Write,FileShare.Read));
    NavMeshCharacterMover target;if(!manager.CharacterDict.TryGetValue(0,out target)||target==null)return;
    var pt=target.transform.position+Vector3.up*1.2000000476837158f;
    var views=new List<View>();
    foreach(var camera in Resources.FindObjectsOfTypeAll<Camera>()) {
      if(camera.targetTexture==null || !(camera.name.StartsWith("RGBCamera")||camera.name.StartsWith("DepthCamera")))continue;
      var p=camera.transform.position;var q=camera.transform.rotation;var uv=camera.WorldToViewportPoint(pt);
      int w=camera.targetTexture!=null?camera.targetTexture.width:camera.pixelWidth;
      int h=camera.targetTexture!=null?camera.targetTexture.height:camera.pixelHeight;
      views.Add(new View{name=camera.name,path=PathOf(camera.transform),width=w,height=h,
        p=new float[]{p.x,p.y,p.z},q=new float[]{q.x,q.y,q.z,q.w},target_uvz=new float[]{uv.x*w,(1-uv.y)*h,uv.z}});
    }
    writer.WriteLine(JsonUtility.ToJson(new Row{unix_ns=(DateTime.UtcNow.Ticks-621355968000000000L)*100L,
      frame=Time.frameCount,game_s=Time.timeAsDouble,real_s=now,target_unity=new float[]{pt.x,pt.y,pt.z},views=views.ToArray()}));writer.Flush();
  }
}
