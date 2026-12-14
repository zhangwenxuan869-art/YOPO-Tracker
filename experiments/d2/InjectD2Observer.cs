using System;
using System.Linq;
using Mono.Cecil;
using Mono.Cecil.Cil;
public static class InjectD2Observer {
 public static void Main(string[] args) {
  var resolver=new DefaultAssemblyResolver();resolver.AddSearchDirectory(args[3]);
  var p=new ReaderParameters {AssemblyResolver=resolver};
  using(var a=AssemblyDefinition.ReadAssembly(args[0],p))using(var h=AssemblyDefinition.ReadAssembly(args[1],p)) {
   var method=a.MainModule.Types.Single(t=>t.Name=="CharacterManager").Methods.Single(m=>m.Name=="Update");
   var tick=h.MainModule.Types.Single(t=>t.Name=="D2Observer").Methods.Single(m=>m.Name=="Tick");
   var il=method.Body.GetILProcessor();var first=method.Body.Instructions[0];
   il.InsertBefore(first,il.Create(OpCodes.Ldarg_0));il.InsertBefore(first,il.Create(OpCodes.Call,a.MainModule.ImportReference(tick)));
   method.Body.MaxStackSize=Math.Max(method.Body.MaxStackSize,1);a.Write(args[2]);
  }
 }
}
