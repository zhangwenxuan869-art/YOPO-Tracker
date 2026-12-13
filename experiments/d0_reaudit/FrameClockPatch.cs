using System;
using System.IO;
using System.Linq;
using Mono.Cecil;
using Mono.Cecil.Cil;

public static class FrameClockPatch {
  public static int Main(string[] args) {
    if (args.Length != 3) throw new ArgumentException("SOURCE_DLL UNITY_CORE_DLL OUTPUT_DLL");
    var resolver = new DefaultAssemblyResolver();
    resolver.AddSearchDirectory(Path.GetDirectoryName(args[0]));
    resolver.AddSearchDirectory(Path.GetDirectoryName(args[1]));
    var parameters = new ReaderParameters { AssemblyResolver=resolver, ReadSymbols=false };
    var assembly=AssemblyDefinition.ReadAssembly(args[0],parameters);
    if (assembly.Name.HasPublicKey) throw new InvalidOperationException("Signed input not supported");
    var mod=assembly.MainModule;
    var type=mod.Types.Single(t=>t.Name=="RosTime");
    var method=type.Methods.Single(m=>m.Name=="get_offset");
    var old=method.Body.Instructions.ToList();
    var pinned=type.Fields.Single(f=>f.Name=="_pinned");
    var offset=type.Fields.Single(f=>f.Name=="_offset");
    var epoch=type.Fields.Single(f=>f.Name=="_unixEpoch");
    var utc=(MethodReference)old.Single(i=>i.OpCode==OpCodes.Call && ((MethodReference)i.Operand).Name=="get_UtcNow").Operand;
    var subtract=(MethodReference)old.Single(i=>i.OpCode==OpCodes.Call && ((MethodReference)i.Operand).Name=="op_Subtraction").Operand;
    var total=(MethodReference)old.Single(i=>i.OpCode==OpCodes.Call && ((MethodReference)i.Operand).Name=="get_TotalSeconds").Operand;
    var game=(MethodReference)old.Single(i=>i.OpCode==OpCodes.Call && ((MethodReference)i.Operand).Name=="get_timeAsDouble").Operand;
    var core=AssemblyDefinition.ReadAssembly(args[1],parameters);
    var frame=mod.ImportReference(core.MainModule.GetType("UnityEngine.Time").Methods.Single(m=>m.Name=="get_frameCount"));
    var cache=new FieldDefinition("_d1OffsetFrame",FieldAttributes.Private|FieldAttributes.Static,mod.TypeSystem.Int32);
    type.Fields.Add(cache);
    var body=new MethodBody(method);method.Body=body;body.InitLocals=true;body.MaxStackSize=2;
    var span=new VariableDefinition(mod.ImportReference(subtract.ReturnType));body.Variables.Add(span);
    var il=body.GetILProcessor();var fresh=Instruction.Create(OpCodes.Call,utc);
    il.Emit(OpCodes.Ldsfld,pinned);il.Emit(OpCodes.Brfalse_S,fresh);
    il.Emit(OpCodes.Call,frame);il.Emit(OpCodes.Ldsfld,cache);il.Emit(OpCodes.Bne_Un_S,fresh);
    il.Emit(OpCodes.Ldsfld,offset);il.Emit(OpCodes.Ret);
    il.Append(fresh);il.Emit(OpCodes.Ldsfld,epoch);il.Emit(OpCodes.Call,subtract);il.Emit(OpCodes.Stloc,span);
    il.Emit(OpCodes.Ldloca_S,span);il.Emit(OpCodes.Call,total);il.Emit(OpCodes.Call,game);il.Emit(OpCodes.Sub);il.Emit(OpCodes.Stsfld,offset);
    il.Emit(OpCodes.Call,frame);il.Emit(OpCodes.Stsfld,cache);
    il.Emit(OpCodes.Ldc_I4_1);il.Emit(OpCodes.Stsfld,pinned);
    il.Emit(OpCodes.Ldsfld,offset);il.Emit(OpCodes.Ret);
    assembly.Write(args[2],new WriterParameters { WriteSymbols=false });
    return 0;
  }
}
