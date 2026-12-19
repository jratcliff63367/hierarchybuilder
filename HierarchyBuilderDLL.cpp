#define HB_EXPORTS
#include "HierarchyBuilderDLL.h"
#include "HierarchyBuilder.h"

using namespace HIERARCHY_BUILDER;

// These opaque handles are the original interface pointers. Convert them
// back to the exact same interface type before making a virtual call.
static HierarchyBuilder *getBuilder(HB_Builder *hb)
{
	return reinterpret_cast<HierarchyBuilder *>(hb);
}

static const HierarchyLink *getLink(const HB_Link *link)
{
	return reinterpret_cast<const HierarchyLink *>(link);
}

extern "C"
{

HB_Builder *hb_create(void)
{
	try
	{
		return reinterpret_cast<HB_Builder *>(HierarchyBuilder::create());
	}
	catch (...)
	{
		return nullptr;
	}
}

void hb_release(HB_Builder *hb)
{
	if (hb)
	{
		getBuilder(hb)->release();
	}
}

void hb_reset(HB_Builder *hb)
{
	if (hb)
	{
		getBuilder(hb)->reset();
	}
}

// The input and build calls can allocate. Keep exceptions inside the DLL.
int32_t hb_addRigidBody(HB_Builder *hb, const char *name)
{
	try
	{
		return hb && name && getBuilder(hb)->addRigidBody(name);
	}
	catch (...)
	{
		return -1;
	}
}

int32_t hb_addJoint(HB_Builder *hb, const char *name, const char *body0, const char *body1)
{
	try
	{
		return hb && name && body0 && body1 && getBuilder(hb)->addJoint(name, body0, body1);
	}
	catch (...)
	{
		return -1;
	}
}

int32_t hb_build(HB_Builder *hb, uint32_t *hierarchyCount)
{
	if (!hierarchyCount)
	{
		return 0;
	}
	*hierarchyCount = 0;
	if (!hb)
	{
		return 0;
	}
	try
	{
		*hierarchyCount = getBuilder(hb)->build();
		return 1;
	}
	catch (...)
	{
		return -1;
	}
}

uint32_t hb_getRigidBodyCount(HB_Builder *hb)
{
	return hb ? getBuilder(hb)->getRigidBodyCount() : 0;
}

const char *hb_getRigidBody(HB_Builder *hb, uint32_t index)
{
	return hb ? getBuilder(hb)->getRigidBody(index) : nullptr;
}

uint32_t hb_getJointCount(HB_Builder *hb)
{
	return hb ? getBuilder(hb)->getJointCount() : 0;
}

const char *hb_getJoint(HB_Builder *hb, uint32_t index, const char **body0, const char **body1)
{
	const char *a = nullptr;
	const char *b = nullptr;
	const char *name = hb ? getBuilder(hb)->getJoint(index, a, b) : nullptr;
	if (body0) *body0 = a;
	if (body1) *body1 = b;
	return name;
}

uint32_t hb_getDisconnectedRigidBodyCount(HB_Builder *hb)
{
	return hb ? getBuilder(hb)->getDisconnectedRigidBodyCount() : 0;
}

const char *hb_getDisconnectedRigidBody(HB_Builder *hb, uint32_t index)
{
	return hb ? getBuilder(hb)->getDisconnectedRigidBody(index) : nullptr;
}

uint32_t hb_getHierarchyCount(HB_Builder *hb)
{
	return hb ? getBuilder(hb)->getHierarchyCount() : 0;
}

const HB_Link *hb_getHierarchyRoot(HB_Builder *hb, uint32_t index)
{
	return hb ? reinterpret_cast<const HB_Link *>(getBuilder(hb)->getHierarchyRoot(index)) : nullptr;
}

const char *hb_linkBody(const HB_Link *link)
{
	return link ? getLink(link)->getRigidBody() : nullptr;
}

uint32_t hb_linkChildCount(const HB_Link *link)
{
	return link ? getLink(link)->getChildCount() : 0;
}

const HB_Link *hb_linkChild(const HB_Link *link, uint32_t index)
{
	return link ? reinterpret_cast<const HB_Link *>(getLink(link)->getChild(index)) : nullptr;
}

const char *hb_linkJoint(const HB_Link *link, uint32_t index,
	const char **parent, const char **child, int32_t *isLoopJoint)
{
	const char *a = nullptr;
	const char *b = nullptr;
	bool loop = false;
	const char *name = link ? getLink(link)->getJoint(index, a, b, loop) : nullptr;
	if (parent) *parent = a;
	if (child) *child = b;
	if (isLoopJoint) *isLoopJoint = loop ? 1 : 0;
	return name;
}

} // extern "C"
