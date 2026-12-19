#pragma once

#include <stdint.h>

#if defined(_WIN32)
#ifdef HB_EXPORTS
#define HB_API __declspec(dllexport)
#else
#define HB_API __declspec(dllimport)
#endif
#else
#define HB_API
#endif

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct HB_Builder HB_Builder;
typedef struct HB_Link HB_Link;

// All allocations stay in the library. Only the builder needs to be released.
// Names are null-terminated UTF-8. The builder copies its inputs. Returned
// names and links are borrowed until the next edit, build, reset or release.
// Use one thread at a time per builder. Never pass a stale or foreign link.
HB_API HB_Builder *hb_create(void);
HB_API void hb_release(HB_Builder *hb);
HB_API void hb_reset(HB_Builder *hb);

// Return 1 on success, 0 for rejected input and -1 on an internal failure.
// After an internal failure, reset or release the builder before using it again.
HB_API int32_t hb_addRigidBody(HB_Builder *hb, const char *name);
HB_API int32_t hb_addJoint(HB_Builder *hb, const char *name, const char *body0, const char *body1);
HB_API int32_t hb_build(HB_Builder *hb, uint32_t *hierarchyCount);

// Input joints retain the endpoint order supplied to hb_addJoint.
HB_API uint32_t hb_getRigidBodyCount(HB_Builder *hb);
HB_API const char *hb_getRigidBody(HB_Builder *hb, uint32_t index);
HB_API uint32_t hb_getJointCount(HB_Builder *hb);
HB_API const char *hb_getJoint(HB_Builder *hb, uint32_t index, const char **body0, const char **body1);

HB_API uint32_t hb_getDisconnectedRigidBodyCount(HB_Builder *hb);
HB_API const char *hb_getDisconnectedRigidBody(HB_Builder *hb, uint32_t index);
HB_API uint32_t hb_getHierarchyCount(HB_Builder *hb);
HB_API const HB_Link *hb_getHierarchyRoot(HB_Builder *hb, uint32_t index);

// Out-of-range queries return NULL. Joint output parameters are optional.
// A loop joint's child is a terminal link referring to an existing body.
HB_API const char *hb_linkBody(const HB_Link *link);
HB_API uint32_t hb_linkChildCount(const HB_Link *link);
HB_API const HB_Link *hb_linkChild(const HB_Link *link, uint32_t index);
HB_API const char *hb_linkJoint(const HB_Link *link, uint32_t index,
	const char **parent, const char **child, int32_t *isLoopJoint);

#ifdef __cplusplus
}
#endif

#undef HB_API
