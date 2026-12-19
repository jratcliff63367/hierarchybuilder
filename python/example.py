from hierarchybuilder import HierarchyBuilder

with HierarchyBuilder() as hb:
    for body in ("base", "arm", "tool", "spare"):
        hb.add_rigid_body(body)
    hb.add_joint("wrist", "arm", "tool")
    hb.add_joint("shoulder", "base", "arm")
    hb.add_joint("brace", "tool", "base")
    result = hb.build()

for tree in result.hierarchies:
    print("Root", tree.root)
    for joint in tree.joints:
        print("  ", joint.name, joint.parent, "->", joint.child,
              "(loop)" if joint.is_loop else "")
print("Disconnected", result.disconnected)
