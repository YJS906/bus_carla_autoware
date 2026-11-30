using System;
using System.IO;
using System.Linq;
using UAssetAPI;
using UAssetAPI.UnrealTypes;
using UAssetAPI.ExportTypes;
using UAssetAPI.PropertyTypes.Objects;
var asset=new UAsset(args[0],EngineVersion.VER_UE4_26);
if(!asset.VerifyBinaryEquality()) throw new Exception("Original roundtrip is not byte exact");
var before=asset.Exports.Select(e=>asset.SerializeJsonObject(e)).ToArray();
var targets=new[]{"Road_Curb_Town05_203","Road_Sidewalk_Town05_198"};
int changes=0;
foreach(var e in asset.Exports) {
 if(e is not NormalExport n || !e.OuterIndex.IsExport() || !targets.Contains(e.OuterIndex.ToExport(asset).ObjectName.ToString()) || e.ObjectName.ToString()!="StaticMeshComponent0")continue;
 if(n.Data.Any(p=>p.Name.ToString()=="CanCharacterStepUpOn"))throw new Exception("Unexpected existing override");
 n.Data.Add(new BytePropertyData(new FName(asset,"CanCharacterStepUpOn")){ByteType=BytePropertyType.FName,EnumType=new FName(asset,"ECanBeCharacterBase"),EnumValue=new FName(asset,"ECB_Yes")});
 Console.WriteLine("Add step-up permission only: "+e.OuterIndex.ToExport(asset).ObjectName);changes++;
}
if(changes!=2)throw new Exception("Target count mismatch");
asset.Write(args[1]);
var reread=new UAsset(args[1],EngineVersion.VER_UE4_26);
if(!reread.VerifyBinaryEquality())throw new Exception("Candidate roundtrip mismatch");
int diffs=0;
for(int i=0;i<asset.Exports.Count;i++) {
 if(before[i]==reread.SerializeJsonObject(reread.Exports[i]))continue;
 // Export serialization offsets can change globally. Compare property lists only
 // separately below; require all semantic export data to match after removal.
 if(reread.Exports[i] is NormalExport n && n.OuterIndex.IsExport() && targets.Contains(n.OuterIndex.ToExport(reread).ObjectName.ToString()) && n.ObjectName.ToString()=="StaticMeshComponent0"){
  n.Data.RemoveAll(p=>p.Name.ToString()=="CanCharacterStepUpOn");diffs++;
 }
}
var original=new UAsset(args[0],EngineVersion.VER_UE4_26);
for(int i=0;i<original.Exports.Count;i++){
 reread.Exports[i].SerialSize=original.Exports[i].SerialSize; reread.Exports[i].SerialOffset=original.Exports[i].SerialOffset;
 if(original.SerializeJsonObject(original.Exports[i])!=reread.SerializeJsonObject(reread.Exports[i]))throw new Exception("Unexpected export data change "+i);
 if(original.Exports[i] is NormalExport a && reread.Exports[i] is NormalExport b && original.SerializeJsonObject(a.Data)!=reread.SerializeJsonObject(b.Data))throw new Exception("Unexpected property change export "+i);
}
Console.WriteLine($"Verified {diffs} overrides; all remaining export properties equal; collisions and geometry untouched");
