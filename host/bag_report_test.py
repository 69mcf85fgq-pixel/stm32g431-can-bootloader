import unittest
from bag_report import analyze, cadence


class TestTiming(unittest.TestCase):
    def test_delivery_order(self):
        _, (e,) = analyze([('RAW',100,1), ('FUSED',101,1), ('CAN_RETRY',102,None),
                           ('CAN_WAIT',105,None), ('RAW',111,2), ('CAN_RESUMED',112,None),
                           ('FUSED',113,1), ('FUSED',120,3), ('RAW',121,3)])
        self.assertEqual((e['CAN_WAIT'],e['raw'],e['pose']), (5,11,20))

    def test_reset_changes_cause(self):
        _, (e,) = analyze([('CAN_WAIT',1,None), ('CAN_WAIT',2,None), ('IMU_WAIT',3,None),
                           ('IMU_RESUMED',4,None), ('RAW',5,1)])
        self.assertEqual((e['CAN_WAIT'],e['IMU_WAIT'],e['raw']), (0,2,4))
        self.assertNotIn('pose',e)
        self.assertNotIn('prev_RAW',e)

    def test_interrupted_calibration(self):
        _, (a,b,c) = analyze([('CAN_RETRY',0,None), ('RAW',1,12), ('CAN_WAIT',2,None),
                              ('RAW',3,13), ('FUSED',4,13), ('IMU_WAIT',5,None)])
        self.assertNotIn('CAN_WAIT',a)
        self.assertNotIn('pose',a)
        self.assertEqual(b['pose'],4)
        self.assertNotIn('raw',c)

    def test_normal(self):
        values, events = analyze([('RAW',0,20), ('RAW',50000000,30), ('RAW',120000000,40)])
        self.assertFalse(events)
        self.assertIn('20.00 ms',cadence(values['RAW'],set()))
        self.assertIn('0.00 ms',cadence(values['RAW'],{2}))
        self.assertIn('不足',cadence([],set()))

    def test_non_monotonic(self):
        with self.assertRaises(ValueError):
            analyze([('RAW',100,10), ('FUSED',99,10)])


if __name__ == '__main__':
    unittest.main()
