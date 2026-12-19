import copy
import unittest

from hierarchybuilder import HierarchyBuilder, Joint, Result


class Tests(unittest.TestCase):
    def setUp(self):
        self.hb = HierarchyBuilder()
        self.addCleanup(self.hb.close)

    def test_inputs(self):
        hb = self.hb
        self.assertEqual(hb.build(), Result((), ()))
        self.assertTrue(hb.add_rigid_body("肩"))
        self.assertFalse(hb.add_rigid_body("肩"))
        self.assertFalse(hb.add_joint("j", "肩", "missing"))
        self.assertEqual(hb.build().disconnected, ("肩",))
        with self.assertRaises(ValueError):
            hb.add_rigid_body("a\0b")
        with self.assertRaises(TypeError):
            hb.add_rigid_body(None)

    def test_loops_and_ownership(self):
        with self.hb as hb:
            for body in ("A", "B", "spare"):
                hb.add_rigid_body(body)
            self.assertTrue(hb.add_joint("first", "A", "B"))
            self.assertFalse(hb.add_joint("first", "B", "A"))
            before = hb.build()
            hb.add_joint("second", "A", "B")
            hb.add_joint("self", "B", "B")
            after = hb.build()
            self.assertEqual(after, hb.build())
            hb.reset()
            self.assertEqual(hb.build(), Result((), ()))
        self.assertEqual(before.disconnected, ("spare",))
        self.assertEqual(len(before.hierarchies[0].joints), 1)
        self.assertEqual(after.hierarchies[0].joints, (
            Joint("first", "A", "B", False),
            Joint("second", "B", "A", True),
            Joint("self", "B", "B", True)))
        with self.assertRaises(RuntimeError):
            hb.build()

    def test_components(self):
        for name in "ABCDE":
            self.hb.add_rigid_body(name)
        self.hb.add_joint("ab", "A", "B")
        self.hb.add_joint("cb", "C", "B")
        self.hb.add_joint("ed", "E", "D")
        first, second = self.hb.build().hierarchies
        self.assertEqual(first.joints[1], Joint("cb", "B", "C", False))
        self.assertEqual(second.root, "E")

    def test_copy(self):
        with self.assertRaises(TypeError):
            copy.copy(self.hb)

    def test_deep_chain(self):
        for i in range(5000):
            self.hb.add_rigid_body(str(i))
            if i:
                self.hb.add_joint(str(i), str(i-1), str(i))
        self.assertEqual(len(self.hb.build().hierarchies[0].joints), 4999)


if __name__ == "__main__":
    unittest.main()
