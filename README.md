# HierarchyBuilder

Given an unordered collection of named rigid bodies and joints, HierarchyBuilder
returns one tree per connected group, identifies joints that close loops, and
lists bodies with no joints separately.

A typical use is importing a robot description that supplies constraints without
a parent-child hierarchy. Use the tree to build the skeleton and keep the loop
joints as additional physical constraints.

## Integration

Add `HierarchyBuilder.cpp` and `HierarchyBuilder.h` to a C++11 or later project.
There are no third-party dependencies. The public header includes only
`<stdint.h>`. All containers and memory management stay in the implementation.

To build the supplied sample from a Visual Studio Developer Command Prompt, run

```bat
cl /EHsc main.cpp HierarchyBuilder.cpp /Fe:example.exe
example.exe
```

With GCC, run

```sh
g++ -std=c++11 main.cpp HierarchyBuilder.cpp -o example
./example
```

## Example

```cpp
#include "HierarchyBuilder.h"

int main(void)
{
    using namespace HIERARCHY_BUILDER;
    HierarchyBuilder *hb = HierarchyBuilder::create();

    hb->addRigidBody("base");
    hb->addRigidBody("arm");
    hb->addRigidBody("tool");
    hb->addRigidBody("spare");

    hb->addJoint("wrist", "arm", "tool");
    hb->addJoint("shoulder", "base", "arm");
    hb->addJoint("brace", "tool", "base");

    hb->build();
    hb->debugPrint();
    hb->release();
    return 0;
}
```

This produces one hierarchy rooted at `base`. The shoulder and wrist form the
chain. The brace closes the loop back to the base. The spare appears only in
the disconnected body list.

## Reading the results

- Register the bodies first. Names are copied and compared case-sensitively.
  Body and joint names must each be unique within their own list. A duplicate
  name, null argument or unknown endpoint returns `false` and leaves inputs unchanged.
- `build()` returns the number of hierarchies. Use `getHierarchyRoot()` to
  start each traversal. Query isolated bodies with `getDisconnectedRigidBodyCount()`
  and `getDisconnectedRigidBody()`.
- `HierarchyBuilder::getJoint()` returns the original endpoints in input order.
  `HierarchyLink::getJoint()` returns the same joint in parent-to-child order.
  These orders can differ. For instance, if A and C both point to B and the
  root is A, the second link runs from B to C.
- Each joint appears exactly once. If `isLoopJoint` is true, `getChild()`
  returns a terminal link naming an existing body. Keep the constraint, skip
  creating another bone, and continue with the next child. A self-joint is a
  loop. Distinct joints between the same two bodies are preserved.
- Out-of-range indexed queries return null. Invalid joint queries clear the
  endpoint pointers and, where applicable, the loop flag.

## Root selection and traversal

Joints can be traversed in either direction. Within each connected group the
first registered body with no incoming non-self joint is preferred as root.
If all bodies have incoming joints, the first registered body in that group
becomes the root. This preserves the root of a consistently directed tree.

An iterative depth-first search examines incident joints in registration order.
A joint to a new body extends the tree. A joint to a previously visited body
closes a loop. Each group with N bodies has N - 1 tree joints. Input order
can change which valid tree is selected when several exist.

Building takes O(bodies + joints) time and storage. Building, printing and
releasing a chain use no recursive calls. The example in `main.cpp` uses a
recursive visitor, so use an explicit stack in client code for very deep chains.

## Ownership and reuse

The builder owns every returned pointer. Copy any data you want to keep before
modifying, rebuilding, resetting or releasing the builder. A successful addition
clears the previous results. Call `build()` again to include the new inputs.
Use `reset()` to discard all inputs and results, and `release()` to destroy
the builder.

## License

Written by John W. Ratcliff. Released under the MIT license as stated in
[HierarchyBuilder.h](HierarchyBuilder.h).
