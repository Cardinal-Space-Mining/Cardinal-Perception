#ifdef CORE_MODULES_PCL_PRECOMPILED
    #undef CORE_MODULES_PCL_PRECOMPILED
#endif
#include <config.hpp>

#ifdef TRAVERSIBILITY_GEN_PRECOMPILED
    #undef TRAVERSIBILITY_GEN_PRECOMPILED
#endif
#include <modules/traversibility_gen.hpp>


using namespace csm::perception;

TRAVERSIBILITY_GEN_INSTANTIATE_CLASS_TEMPLATE(
    MappingPointType,
    TraversibilityPointType)

// needs no PCL classes since it looks up neighbors with ColumnIndex. If it does
// again, bring the macro back too (traversibility_gen.hpp):
// TRAVERSIBILITY_GEN_INSTANTIATE_PCL_DEPENDENCIES(MappingPointType, TraversibilityPointType)   // <-- use if template types are non-pcl (ie. core classes need to be compiled)
