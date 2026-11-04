#!/usr/bin/env bash
set -euo pipefail
# Build only the CARLA client/TM executable. CARLA server and Python wheel remain unchanged.
fetch_revision() {
  local url="$1" revision="$2" destination="$3"
  git init -q "$destination"
  git -C "$destination" remote add origin "$url"
  git -C "$destination" fetch -q --depth 1 origin "$revision"
  git -C "$destination" checkout -q --detach FETCH_HEAD
  test "$(git -C "$destination" rev-parse HEAD)" = "$revision"
}
fetch_revision https://github.com/carla-simulator/carla.git 294096eb1c38eabf246e4f3a9cdab704e33a7f4c /opt/tm-source
fetch_revision https://github.com/carla-simulator/rpclib.git 8430cddd7b86a19e19823fac3d72d899794f7256 /opt/tm-rpc-source
fetch_revision https://github.com/carla-simulator/recastnavigation.git e23d9199687d8032b8163c4cb1cb9c8f0bc38fbe /opt/tm-recast-source
git -C /opt/tm-source apply --check /opt/tm-build-source/zero-target.patch
git -C /opt/tm-source apply /opt/tm-build-source/zero-target.patch
git -C /opt/tm-source apply --check /opt/tm-build-source/preserve-blocked.patch
git -C /opt/tm-source apply /opt/tm-build-source/preserve-blocked.patch
cmake -S /opt/tm-rpc-source -B /opt/tm-rpc-build -DCMAKE_INSTALL_PREFIX=/opt/tm-deps -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_BUILD_TYPE=Release -DRPCLIB_BUILD_TESTS=OFF -DRPCLIB_BUILD_EXAMPLES=OFF
cmake --build /opt/tm-rpc-build -j2
cmake --install /opt/tm-rpc-build
cmake -S /opt/tm-recast-source -B /opt/tm-recast-build -DCMAKE_INSTALL_PREFIX=/opt/tm-deps -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_BUILD_TYPE=Release -DRECASTNAVIGATION_DEMO=OFF -DRECASTNAVIGATION_TEST=OFF
cmake --build /opt/tm-recast-build -j2
cmake --install /opt/tm-recast-build
cmake -S /opt/tm-build-source -B /opt/tm-build
cmake --build /opt/tm-build --target carla_bus_traffic_manager -j2
install -D /opt/tm-build/carla_bus_traffic_manager /opt/carla-bus/bin/carla_bus_traffic_manager
python3 - <<'PY'
import hashlib,json,subprocess
from pathlib import Path
r={'upstream':{p:subprocess.check_output(['git','-C',p,'rev-parse','HEAD'],text=True).strip() for p in ['/opt/tm-source','/opt/tm-rpc-source','/opt/tm-recast-source']},'sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path('/opt/carla-bus/bin/carla_bus_traffic_manager'),*Path('/opt/tm-build-source').glob('*')] if p.is_file()}}
Path('/opt/carla-bus/bin/traffic-manager-build.json').write_text(json.dumps(r,indent=2)+'\n')
PY
