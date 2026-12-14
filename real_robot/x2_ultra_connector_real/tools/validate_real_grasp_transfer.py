"""Offline regression only. Never connects to the robot or advances simulation."""
import argparse
import json
from pathlib import Path
import shutil
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from x2_kinematics.real_grasp import digest, register, write


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    original = ROOT/'reports/panda_method_transfer_pilot_v6'
    source = original/'seed4301001/original_perception'
    observations = a.output/'observations'; observations.mkdir()
    priors, baseline = {}, {}
    for role in ('plug', 'socket'):
        shutil.copyfile(source/(role+'_000_observations.npz'), observations/(role+'_observations.npz'))
        record = json.loads((source/(role+'_000_registration.json')).read_text(encoding='utf-8'))
        priors[role] = np.linalg.inv(record['request']['initial']['object'])
        baseline[role] = np.linalg.inv(record['result']['object']['A'])
    write(a.output/'priors.json', dict(T_torso_body=priors,
        source='Same workstation priors saved before original v6 inference, not evaluated ground truth'))
    result = register(observations, original/'head_standard_reference', a.output/'priors.json', a.output/'registered')
    errors = {r:dict(translation_difference_mm=float(np.linalg.norm(result[r][:3, 3]-baseline[r][:3, 3])*1000),
        rotation_difference_deg=float(np.degrees(Rotation.from_matrix(result[r][:3, :3]@baseline[r][:3, :3].T).magnitude()))) for r in baseline}
    write(a.output/'regression.json', dict(errors=errors, source='Saved X2 v6 simulated observations replayed offline',
        real_camera_test=False, new_grasp_trial=False, robot_commands_sent=0,
        note='Numerical regression of same Panda worker through new hardware-neutral API; not real-world accuracy evidence',
        observation_sha256={r:digest(observations/(r+'_observations.npz')) for r in baseline}))
    print(json.dumps(errors))


if __name__ == '__main__':
    main()
