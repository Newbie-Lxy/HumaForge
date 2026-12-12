import unittest,sys
from pathlib import Path
from waste_facts import tool_table_state
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from scenes import scene
class W:
 def __init__(self,z=.72,support=None):self.z=z;self.support=support or {}
 def bounds(self,n):return ([0,0,self.z],[1,1,1.2])
 def objcontact(self,n,selector,vertical):return self.support.get(n,0)
class ToolTable(unittest.TestCase):
 def test_actual_table_support_required(self):
  self.assertFalse(tool_table_state(W(.0,{'long_brush':6,'pan_bucket':8}),.718)['tools_on_original_table'])
  self.assertFalse(tool_table_state(W(),.718)['tools_on_original_table'])
  self.assertTrue(tool_table_state(W(.72,{'long_brush':6,'pan_bucket':8}),.718)['tools_on_original_table'])
 def test_all_official_scenes_use_fixed_table_and_free_tools(self):
  for seed in [1001,1002,1003]:
   s=scene('H02',seed=seed);top=next(b for b in s['boxes'] if b['name']=='h02_tool_table_top')
   self.assertAlmostEqual(top['pos'][2]+top['size'][2]/2,.718);self.assertTrue(top['collision'])
   for o in s['objects']:
    if o['name'] in ['long_brush','pan_handle','pan_bucket']:self.assertGreater(o['pos'][2],.8);self.assertEqual(o['kind'],'rigid')
   for m in s['marks']:
    if m['name'] in ['brush_return','pan_return']:self.assertGreater(m['z'],.718)
if __name__=='__main__':unittest.main()
