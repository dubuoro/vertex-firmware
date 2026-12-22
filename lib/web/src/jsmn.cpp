// The one translation unit that holds the code of jsmn, built without the warnings of the project.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wshadow"
#define JSMN_STRICT
#define JSMN_PARENT_LINKS
#include "vertex/web/third_party/jsmn.h"
#pragma GCC diagnostic pop
