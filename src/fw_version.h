#ifndef FW_VERSION_H
#define FW_VERSION_H

// Set from CMakeLists.txt's project(VERSION ...) and `git rev-parse`
#ifndef FW_VERSION_MAJOR
#define FW_VERSION_MAJOR 0
#endif
#ifndef FW_VERSION_MINOR
#define FW_VERSION_MINOR 0
#endif
#ifndef FW_VERSION_PATCH
#define FW_VERSION_PATCH 0
#endif
#ifndef FW_GIT_HASH
#define FW_GIT_HASH 0x00000000u
#endif

#endif // FW_VERSION_H
