#ifndef LIBXML_PARSER_STUB_H
#define LIBXML_PARSER_STUB_H

#include "tree.h"

inline void xmlInitParser() {}
inline void xmlCleanupParser() {}

inline xmlDocPtr xmlParseFile(const char* filename) {
    (void)filename;
    return nullptr;
}

inline xmlDocPtr xmlParseMemory(const char* buffer, int size) {
    (void)buffer; (void)size;
    return nullptr;
}

inline void xmlFreeDoc(xmlDocPtr doc) { (void)doc; }

inline int xmlSaveFile(const char* filename, xmlDocPtr doc) {
    (void)filename; (void)doc;
    return 0;
}

inline int xmlSaveFormatFile(const char* filename, xmlDocPtr doc, int format) {
    (void)filename; (void)doc; (void)format;
    return 0;
}

#endif  // LIBXML_PARSER_STUB_H
