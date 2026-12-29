using UnityEngine;
using System;using System.IO;using System.Collections;using System.Reflection;
[KSPAddon(KSPAddon.Startup.MainMenu,true)]
public class JoolBenchLoader : MonoBehaviour {
 string root;int frame;
 IEnumerator Start(){
   if(!KSPUtil.ApplicationRootPath.Contains("QingLanKSP_test_3190")||Array.IndexOf(Environment.GetCommandLineArgs(),"-QLJool")<0)yield break;
   DontDestroyOnLoad(this); Application.runInBackground=true;
   yield return new WaitForSecondsRealtime(4);
   HighLogic.SaveFolder="JLFlight";
   Game g=GamePersistence.LoadGame("persistent","JLFlight",true,false);
   HighLogic.CurrentGame=g; g.startScene=GameScenes.SPACECENTER;g.Start();
   while(HighLogic.LoadedScene!=GameScenes.SPACECENTER)yield return null;
   yield return new WaitForSecondsRealtime(4);root=KSPUtil.ApplicationRootPath;
   Application.targetFrameRate=100;
   Debug.Log("[JL] KSC ready "+Planetarium.GetUniversalTime());
 }
 void Update(){
   if(root==null||++frame%5!=0)return;
   if(File.Exists(root+"JLstop")){Application.Quit();return;}
   if(File.Exists(root+"JLrun")){
      File.Delete(root+"JLrun");
      var a=Assembly.Load(File.ReadAllBytes(root+"JL.bytes"));
      gameObject.AddComponent(a.GetType("QingLan.JoolBench"));
   }
 }
}
