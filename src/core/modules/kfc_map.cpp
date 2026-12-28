#ifdef CORE_MODULES_PCL_PRECOMPILED
    #undef CORE_MODULES_PCL_PRECOMPILED
#endif
#include <config.hpp>

#ifdef KFC_MAP_PRECOMPILED
    #undef KFC_MAP_PRECOMPILED
#endif
#include <modules/kfc_map.hpp>


using namespace csm::perception;

KFC_MAP_INSTANTIATE_CLASS_TEMPLATE(MappingPointType)

#if PERCEPTION_USE_NULL_RAY_DELETION
KFC_MAP_INSTANTIATE_UPDATE_FUNC_TEMPLATE(MappingPointType, RayDirectionType)
#endif
