#include "HierarchyBuilder.h"
#include <stdio.h>
#include <string>
#include <unordered_map>
#include <vector>

namespace HIERARCHY_BUILDER
{

namespace
{

typedef std::unordered_map< std::string, uint32_t > NameMap;
typedef std::vector< uint32_t > IndexVector;

class RigidBodyRef
{
public:
	std::string	mName;
	IndexVector	mJoints;	// Indices into the original list of joints
	bool		mHasParent{ false };
};

class JointRef
{
public:
	std::string	mName;
	uint32_t	mBody0;
	uint32_t	mBody1;
};

class Link;

typedef std::vector< Link * > LinkVector;

class Link : public HierarchyLink
{
public:
	Link(const char *body, const char *joint, bool isLoopJoint) :
		mRigidBody(body),
		mJointName(joint),
		mIsLoopJoint(isLoopJoint)
	{
	}

	virtual const char *getRigidBody(void) const override final
	{
		return mRigidBody;
	}

	virtual uint32_t getChildCount(void) const override final
	{
		return uint32_t(mChildren.size());
	}

	virtual const char *getJoint(uint32_t index, const char *&body0, const char *&body1, bool &isLoopJoint) const override final
	{
		const char *ret = nullptr;
		body0 = nullptr;
		body1 = nullptr;
		isLoopJoint = false;
		if (index < mChildren.size())
		{
			const Link *child = mChildren[index];
			body0 = mRigidBody;
			body1 = child->mRigidBody;
			isLoopJoint = child->mIsLoopJoint;
			ret = child->mJointName;
		}
		return ret;
	}

	virtual const HierarchyLink *getChild(uint32_t index) const override final
	{
		return index < mChildren.size() ? mChildren[index] : nullptr;
	}

	virtual void printChain(uint32_t depth) const override final
	{
		// Use an explicit stack so a long chain doesn't exhaust the call stack.
		struct PrintEntry
		{
			const Link	*mLink;
			uint32_t	mDepth;
		};
		std::vector< PrintEntry > stack;
		stack.push_back({ this, depth });
		while (!stack.empty())
		{
			PrintEntry entry = stack.back();
			stack.pop_back();
			const Link *parent = entry.mLink;
			for (auto child : parent->mChildren)
			{
				for (uint32_t i = 0; i < entry.mDepth; i++)
				{
					printf("    ");
				}
				printf("%s->%s  : JointName: %s : IsLoopJoint(%s)\r\n",
					parent->mRigidBody, child->mRigidBody, child->mJointName,
					child->mIsLoopJoint ? "true" : "false");
			}
			for (uint32_t i = parent->getChildCount(); i; i--)
			{
				stack.push_back({ parent->mChildren[i-1], entry.mDepth+1 });
			}
		}
	}

	const char	*mRigidBody;
	const char	*mJointName;
	bool		mIsLoopJoint;
	LinkVector	mChildren;	// The builder owns all of the links
};

// Keep traversal state separate from the inputs. Each body resumes at the
// next joint when we return from one of its children.
class Visit
{
public:
	Link		*mLink{ nullptr };
	uint32_t	mNextJoint{ 0 };
};

class HierarchyBuilderImpl : public HierarchyBuilder
{
public:
	virtual void reset(void) override final
	{
		clearResults();
		mRigidBodies.clear();
		mJoints.clear();
		mBodyIndex.clear();
		mJointIndex.clear();
	}

	virtual bool addRigidBody(const char *id) override final
	{
		if (!id || mBodyIndex.find(id) != mBodyIndex.end())
		{
			return false;
		}

		clearResults();
		RigidBodyRef body;
		body.mName = id;
		mBodyIndex[body.mName] = getRigidBodyCount();
		mRigidBodies.push_back(body);
		return true;
	}

	virtual bool addJoint(const char *jointId, const char *body0, const char *body1) override final
	{
		if (!jointId || !body0 || !body1 || mJointIndex.find(jointId) != mJointIndex.end())
		{
			return false;
		}
		auto b0 = mBodyIndex.find(body0);
		auto b1 = mBodyIndex.find(body1);
		if (b0 == mBodyIndex.end() || b1 == mBodyIndex.end())
		{
			return false;
		}

		clearResults();
		JointRef joint;
		joint.mName = jointId;
		joint.mBody0 = b0->second;
		joint.mBody1 = b1->second;
		uint32_t index = getJointCount();
		mJointIndex[joint.mName] = index;
		mJoints.push_back(joint);

		// A joint can be reached from either end. Store a self joint just once.
		mRigidBodies[joint.mBody0].mJoints.push_back(index);
		if (joint.mBody0 != joint.mBody1)
		{
			mRigidBodies[joint.mBody1].mJoints.push_back(index);
			mRigidBodies[joint.mBody1].mHasParent = true;
		}
		return true;
	}

	virtual uint32_t build(void) override final
	{
		clearResults();

		// At most one root per body and exactly one child per joint.
		// Reserve them up front so pointers to links remain valid.
		mLinks.reserve(mRigidBodies.size() + mJoints.size());
		std::vector< Visit > visits(mRigidBodies.size());
		std::vector< uint8_t > used(mJoints.size(), 0);
		IndexVector stack;

		// Prefer the original root of an already directed hierarchy. A cycle
		// may have no such root, so pick up any remaining bodies on pass two.
		for (uint32_t pass = 0; pass < 2; pass++)
		{
			for (uint32_t i = 0; i < mRigidBodies.size(); i++)
			{
				const RigidBodyRef &body = mRigidBodies[i];
				if (body.mJoints.empty())
				{
					if (pass == 0)
					{
						mDisconnected.push_back(i);
					}
					continue;
				}
				if (visits[i].mLink || (pass == 0 && body.mHasParent))
				{
					continue;
				}

				mLinks.emplace_back(body.mName.c_str(), nullptr, false);
				visits[i].mLink = &mLinks.back();
				mRoots.push_back(visits[i].mLink);
				stack.push_back(i);

				// Depth first search. Visit each body once, but keep every
				// joint, including parallel joints and joints back to an ancestor.
				while (!stack.empty())
				{
					uint32_t parent = stack.back();
					Visit &v = visits[parent];
					const IndexVector &joints = mRigidBodies[parent].mJoints;
					if (v.mNextJoint == joints.size())
					{
						stack.pop_back();
						continue;
					}

					uint32_t index = joints[v.mNextJoint++];
					if (used[index])
					{
						continue;
					}
					used[index] = 1;
					const JointRef &joint = mJoints[index];
					uint32_t child = joint.mBody0 == parent ? joint.mBody1 : joint.mBody0;
					bool isLoop = visits[child].mLink != nullptr;
					mLinks.emplace_back(getRigidBody(child), joint.mName.c_str(), isLoop);
					v.mLink->mChildren.push_back(&mLinks.back());

					// A loop is a terminal reference, never a pointer back
					// into the chain. Even an unconditional walk terminates.
					if (!isLoop)
					{
						visits[child].mLink = &mLinks.back();
						stack.push_back(child);
					}
				}
			}
		}
		return getHierarchyCount();
	}

	virtual uint32_t getDisconnectedRigidBodyCount(void) override final
	{
		return uint32_t(mDisconnected.size());
	}

	virtual const char *getDisconnectedRigidBody(uint32_t index) override final
	{
		return index < mDisconnected.size() ? getRigidBody(mDisconnected[index]) : nullptr;
	}

	virtual uint32_t getHierarchyCount(void) const override final
	{
		return uint32_t(mRoots.size());
	}

	virtual const HierarchyLink *getHierarchyRoot(uint32_t index) const override final
	{
		return index < mRoots.size() ? mRoots[index] : nullptr;
	}

	virtual void debugPrint(void) override final
	{
		printf("DisconnectedRigidBodyCount: %u\r\n", getDisconnectedRigidBodyCount());
		for (auto i : mDisconnected)
		{
			printf("    %s\r\n", getRigidBody(i));
		}
		printf("Found %u hierarchies\r\n", getHierarchyCount());
		for (uint32_t i = 0; i < mRoots.size(); i++)
		{
			printf("Hierarchy[%u] with root node of: %s\r\n", i, mRoots[i]->getRigidBody());
			mRoots[i]->printChain(0);
		}
	}

	virtual uint32_t getRigidBodyCount(void) override final
	{
		return uint32_t(mRigidBodies.size());
	}

	virtual const char *getRigidBody(uint32_t index) override final
	{
		return index < mRigidBodies.size() ? mRigidBodies[index].mName.c_str() : nullptr;
	}

	virtual uint32_t getJointCount(void) override final
	{
		return uint32_t(mJoints.size());
	}

	virtual const char *getJoint(uint32_t index, const char *&body0, const char *&body1) override final
	{
		const char *ret = nullptr;
		body0 = nullptr;
		body1 = nullptr;
		if (index < mJoints.size())
		{
			const JointRef &joint = mJoints[index];
			body0 = getRigidBody(joint.mBody0);
			body1 = getRigidBody(joint.mBody1);
			ret = joint.mName.c_str();
		}
		return ret;
	}

	virtual void release(void) override final
	{
		delete this;
	}

private:
	void clearResults(void)
	{
		mRoots.clear();
		mLinks.clear();
		mDisconnected.clear();
	}

	NameMap						mBodyIndex;
	NameMap						mJointIndex;
	std::vector< RigidBodyRef >	mRigidBodies;
	std::vector< JointRef >		mJoints;
	std::vector< Link >			mLinks;
	LinkVector					mRoots;
	IndexVector					mDisconnected;
};

} // end of anonymous namespace

HierarchyBuilder *HierarchyBuilder::create(void)
{
	return new HierarchyBuilderImpl;
}

} // end of HIERARCHY_BUILDER namespace
