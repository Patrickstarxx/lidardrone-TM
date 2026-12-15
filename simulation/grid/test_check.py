import copy
import unittest
import yaml

from check import CASE, clearance, parse, validate


class Grid(unittest.TestCase):
    def test_rosparse(self):
        self.assertEqual(len(parse()),6)

    def test_reject(self):
        original=yaml.safe_load(CASE.read_text())
        for f in ('order','numeric','missing','last','frame','nan'):
            with self.subTest(f=f):
                rows=copy.deepcopy(original)
                if f=='order': rows[0],rows[1]=rows[1],rows[0]
                if f=='numeric': rows[0]['pose']['position']['x']=0
                if f=='missing': rows.pop()
                if f=='last': rows[-1]['header']['frame_id']='world'
                if f=='frame': rows[0]['header']['frame_id']='invalid'
                if f=='nan': rows[1]['pose']['orientation']['w']=float('nan')
                with self.assertRaises(ValueError):
                    validate(rows,original[-1])

    def test_crossing_between_endpoints(self):
        box={'center_m':[.35,0,0], 'size_m':[.01,.01,.01]}
        self.assertLess(clearance((-1,0,0),(1,0,0),box,.35),0)
        with self.assertRaises(ValueError):
            clearance((-1,0,0),(1,1,0),box,.35)


if __name__=='__main__':
    unittest.main()
