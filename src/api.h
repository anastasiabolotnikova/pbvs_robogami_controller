#pragma once

#if defined _WIN32 || defined __CYGWIN__
#  define PBVSRobogamiController_DLLIMPORT __declspec(dllimport)
#  define PBVSRobogamiController_DLLEXPORT __declspec(dllexport)
#  define PBVSRobogamiController_DLLLOCAL
#else
// On Linux, for GCC >= 4, tag symbols using GCC extension.
#  if __GNUC__ >= 4
#    define PBVSRobogamiController_DLLIMPORT __attribute__((visibility("default")))
#    define PBVSRobogamiController_DLLEXPORT __attribute__((visibility("default")))
#    define PBVSRobogamiController_DLLLOCAL __attribute__((visibility("hidden")))
#  else
// Otherwise (GCC < 4 or another compiler is used), export everything.
#    define PBVSRobogamiController_DLLIMPORT
#    define PBVSRobogamiController_DLLEXPORT
#    define PBVSRobogamiController_DLLLOCAL
#  endif // __GNUC__ >= 4
#endif // defined _WIN32 || defined __CYGWIN__

#ifdef PBVSRobogamiController_STATIC
// If one is using the library statically, get rid of
// extra information.
#  define PBVSRobogamiController_DLLAPI
#  define PBVSRobogamiController_LOCAL
#else
// Depending on whether one is building or using the
// library define DLLAPI to import or export.
#  ifdef PBVSRobogamiController_EXPORTS
#    define PBVSRobogamiController_DLLAPI PBVSRobogamiController_DLLEXPORT
#  else
#    define PBVSRobogamiController_DLLAPI PBVSRobogamiController_DLLIMPORT
#  endif // PBVSRobogamiController_EXPORTS
#  define PBVSRobogamiController_LOCAL PBVSRobogamiController_DLLLOCAL
#endif // PBVSRobogamiController_STATIC
