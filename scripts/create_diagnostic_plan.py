"""Параметры 40 планируемых испытаний. Создание плана не запускает симулятор."""

import argparse
import json
from pathlib import Path


def plan():
    cases = []
    for label in ('normal', 'propulsion', 'navigation', 'communication'):
        for i in range(10):
            parameters = {'duration_s': 30, 'fault_start_s': None if label == 'normal' else 10,
                          'depth_m': 5+i, 'seed': 1000+len(cases), 'window_s': 5}
            if label == 'normal':
                parameters.update(command=0.1+0.02*i,
                                  profile=['steady', 'slowdown', 'reverse', 'startup', 'turn'][i % 5])
            elif label == 'propulsion':
                parameters.update(thruster=['horizontal_left', 'horizontal_right',
                                             'vertical_front', 'vertical_rear'][i % 4],
                                  target_rpm_fraction=[0, 0.15, 0.3, 0.5, 0.6][i % 5],
                                  command=0.3)
            elif label == 'navigation':
                parameters.update(drift_axis=['x', 'y'][i % 2],
                                  drift_rate_m_s=round(0.1+0.05*i, 2),
                                  source='navigation estimate only; DVL and IMU unchanged')
            else:
                parameters.update(profile=['delay', 'loss', 'node_outage', 'link_outage',
                                           'recovery'][i % 5],
                                  delay_s=round(0.3+0.1*i, 2), loss_probability=round(0.05+0.03*i, 2),
                                  outage_duration_s=4+i % 3)
            cases.append({'id': f'{label}-{i+1:02}', 'expected_class': label,
                          'status': 'planned_not_executed', 'parameters': parameters})
    return {'scope': 'simulation test plan; parameter values require pilot calibration',
            'cases': cases}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(plan(), ensure_ascii=False, indent=2)+'\n')


if __name__ == '__main__':
    main()
