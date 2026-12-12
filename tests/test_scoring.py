import unittest
from autobench.scoring import StrictMonitor

class StrictHistoryTests(unittest.TestCase):
    def monitor(self, rule): return StrictMonitor(rule,max_gap_s=.1)
    def test_order_objects_and_initial_truth(self):
        rule={'op':'before','first':'target/open','then':'target/released'}
        for sequence,expected in [
            ([(False,False),(True,False),(False,True)],True),
            ([(False,False),(False,True),(True,False)],False),
            ([(True,True),(True,True),(True,True)],False),
            ([(False,False),(True,True),(True,True)],False),
        ]:
            m=self.monitor(rule)
            for i,(a,b) in enumerate(sequence): r=m.update(i*.1,{'target/open':a,'target/released':b,'wrong/open':True})
            self.assertEqual(r['success'],expected)
    def test_hold_boundaries_regression_and_duplicates(self):
        m=self.monitor({'op':'hold','key':'released','seconds':.2})
        self.assertFalse(m.update(0,{'released':True})['success'])
        self.assertFalse(m.update(.1,{'released':True})['success'])
        self.assertFalse(m.update(.1,{'released':True})['success'])
        self.assertTrue(m.update(.2,{'released':True})['success'])
        self.assertFalse(m.update(.3,{'released':False})['success'])
        self.assertFalse(m.update(.4,{'released':True})['success'])
    def test_legal_alternative_and_forbid(self):
        m=self.monitor({'op':'all','rules':[{'op':'any','rules':[{'op':'event','key':'left'},{'op':'event','key':'right'}]}, {'op':'forbid','key':'wrong'}]})
        m.update(0,{'left':False,'right':False,'wrong':False})
        self.assertTrue(m.update(.1,{'left':False,'right':True,'wrong':False})['success'])
        self.assertFalse(m.update(.2,{'left':False,'right':True,'wrong':True})['success'])
        self.assertFalse(m.update(.3,{'left':True,'right':False,'wrong':False})['success'])
    def test_reset_missing_gap_and_conflicting_same_time(self):
        m=self.monitor({'op':'state','key':'released'})
        self.assertEqual(m.update(0,{})['status'],'inconclusive')
        self.assertEqual(m.update(.1,{'released':True})['status'],'inconclusive')
        m.reset();self.assertTrue(m.update(0,{'released':True})['success'])
        self.assertEqual(m.update(.11,{'released':True})['status'],'inconclusive')
        m.reset();m.update(0,{'released':True})
        self.assertEqual(m.update(0,{'released':False})['status'],'inconclusive')
    def test_no_release_no_success_and_repeat_no_extra_score(self):
        m=self.monitor({'op':'all','rules':[{'op':'event','key':'contact'},{'op':'hold','key':'released','seconds':.1}]})
        m.update(0,{'contact':False,'released':False})
        self.assertFalse(m.update(.1,{'contact':True,'released':False})['success'])
        m.update(.2,{'contact':False,'released':True})
        r=m.update(.3,{'contact':True,'released':True})
        self.assertTrue(r['success']);self.assertEqual(r['events']['contact'],.1)
        m.reset();self.assertFalse(m.update(0,{'contact':True,'released':True})['success'])
    def test_maintain_is_episode_long(self):
        m=self.monitor({'op':'maintain','key':'safe'})
        self.assertTrue(m.update(0,{'safe':True})['success'])
        self.assertFalse(m.update(.1,{'safe':False})['success'])
        self.assertFalse(m.update(.2,{'safe':True})['success'])
