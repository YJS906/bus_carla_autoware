import sys
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from analyze_bus_stop_calibration import summarize


class StopCalibrationAnalysisTest(unittest.TestCase):
    def fixture(self):
        rows=[]
        for frame,speed in enumerate([1.,.9,.4,.3,.2]):
            rows.append(dict(native_frame=frame,native_sim_time=frame*.025,
                             speed_mps=speed,acceleration_mps2=-4.,brake=.1,
                             throttle=0.,gear=1,hand_brake=False,
                             control_same_observed_frame=True))
        return {'samples':[{'frame':0},{'frame':4}]},rows

    def test_raw_peak_preserved_with_both_comparison_phases(self):
        control,rows=self.fixture()
        result=summarize(control,rows)
        self.assertAlmostEqual(result['minimum_acceleration_mps2'],-20.)
        self.assertEqual(len(result['comparison_50ms_phases']),2)
        for phase in result['comparison_50ms_phases']:
            self.assertAlmostEqual(phase['minimum_acceleration_mps2'],-12.)

    def test_setup_frames_excluded_and_gaps_reported(self):
        control,rows=self.fixture()
        rows[0]['speed_mps']=100.
        control['samples'][0]['frame']=1
        rows=[r for r in rows if r['native_frame']!=2]
        result=summarize(control,rows)
        self.assertEqual(result['missing_native_frames'],1)
        self.assertAlmostEqual(result['minimum_acceleration_mps2'],-4.)

    def test_ten_ms_recording_keeps_raw_spike_and_all_five_phases(self):
        _,template=self.fixture()
        rows=[]
        for frame in range(16):
            row=dict(template[0],native_frame=frame,native_sim_time=frame*.01,
                     speed_mps=1.-frame*.01-(.2 if frame>=7 else 0.))
            rows.append(row)
        result=summarize({'samples':[{'frame':0},{'frame':15}]},rows)
        self.assertAlmostEqual(result['minimum_acceleration_mps2'],-21.)
        self.assertEqual([p['frame_phase']for p in result['comparison_50ms_phases']],list(range(5)))
        for phase in result['comparison_50ms_phases']:
            self.assertAlmostEqual(phase['minimum_acceleration_mps2'],-5.)


if __name__=='__main__':unittest.main()
