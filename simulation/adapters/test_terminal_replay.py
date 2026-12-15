import unittest
import numpy as np
from terminal_replay import expiry, hold, output, sample


class Replay(unittest.TestCase):
    def test_window(self):
        self.assertTrue(expiry(2,1.99,2,3,True,True))
        for args in [(1.8,2,3,True,True),(2.01,2,3,True,True),
                     (1.99,2.1,3,True,True),(1.99,2,2,True,True),
                     (1.99,2,3,False,True),(1.99,2,3,True,False),
                     (1.99,1.999,3,True,True)]:
            self.assertFalse(expiry(2,*args))

    def test_linear_endpoint(self):
        t = np.arange(-3.,5.)
        p = np.arange(4.)[:,None]*np.ones((1,3))
        state = sample(t,p,3,1.)
        np.testing.assert_allclose(state,[[2]*3,[1]*3,[0]*3])
        new, yaw, rate = hold(state[0],-3.14)
        self.assertEqual((yaw,rate),(-3.14,0.))
        np.testing.assert_allclose(new[1:],0)
        np.testing.assert_allclose(output(new,np.ones(3)*2.1),[-.06,-.06,-.08])
        np.testing.assert_allclose(output(state,np.ones(3)*2.1),[.74,.74,-.08])


if __name__ == '__main__':
    unittest.main()
