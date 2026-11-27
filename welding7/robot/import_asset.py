from pathlib import Path
import isaacsim
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
import omni.kit.commands
b=Path(__file__).resolve().parent
ok,cfg=omni.kit.commands.execute('URDFCreateImportConfig');assert ok
cfg.fix_base=True;cfg.merge_fixed_joints=False;cfg.import_inertia_tensor=True;cfg.distance_scale=1;cfg.make_default_prim=True;cfg.self_collision=True;cfg.default_drive_strength=1000;cfg.default_position_drive_damping=100
ok,result=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(b/'iimt5_torch_resolved.urdf'),import_config=cfg,dest_path=str(b/'iimt5_torch.usd'));assert ok,(ok,result)
for _ in range(20):app.update()
print('IMPORTED',result,flush=True)
app.close()
