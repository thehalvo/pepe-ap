#ifndef LIBXML_TREE_STUB_H
#define LIBXML_TREE_STUB_H

typedef unsigned char xmlChar;
typedef struct _xmlDoc* xmlDocPtr;
typedef struct _xmlNode* xmlNodePtr;
typedef struct _xmlAttr* xmlAttrPtr;
typedef struct _xmlNs* xmlNsPtr;

struct _xmlDoc {
    xmlNodePtr children;
    xmlNodePtr last;
    struct _xmlDoc* parent;
    const xmlChar* name;
    const xmlChar* version;
    const xmlChar* encoding;
};

struct _xmlNode {
    xmlNodePtr children;
    xmlNodePtr last;
    xmlNodePtr parent;
    xmlNodePtr next;
    xmlNodePtr prev;
    xmlDocPtr doc;
    const xmlChar* name;
    const xmlChar* content;
    xmlAttrPtr properties;
    xmlNsPtr ns;
    int type;
};

struct _xmlAttr {
    xmlNodePtr children;
    xmlAttrPtr next;
    const xmlChar* name;
};

struct _xmlNs {
    const xmlChar* href;
    const xmlChar* prefix;
};

enum xmlElementType {
    XML_ELEMENT_NODE = 1,
    XML_ATTRIBUTE_NODE = 2,
    XML_TEXT_NODE = 3,
    XML_CDATA_SECTION_NODE = 4,
    XML_COMMENT_NODE = 8,
    XML_DOCUMENT_NODE = 9
};

inline xmlDocPtr xmlNewDoc(const xmlChar* version) {
    (void)version;
    return nullptr;
}

inline xmlNodePtr xmlNewNode(xmlNsPtr ns, const xmlChar* name) {
    (void)ns; (void)name;
    return nullptr;
}

inline void xmlDocSetRootElement(xmlDocPtr doc, xmlNodePtr root) {
    (void)doc; (void)root;
}

inline xmlNodePtr xmlDocGetRootElement(xmlDocPtr doc) {
    (void)doc;
    return nullptr;
}

inline xmlNodePtr xmlNewChild(xmlNodePtr parent, xmlNsPtr ns, const xmlChar* name, const xmlChar* content) {
    (void)parent; (void)ns; (void)name; (void)content;
    return nullptr;
}

inline xmlAttrPtr xmlNewProp(xmlNodePtr node, const xmlChar* name, const xmlChar* value) {
    (void)node; (void)name; (void)value;
    return nullptr;
}

inline xmlChar* xmlGetProp(xmlNodePtr node, const xmlChar* name) {
    (void)node; (void)name;
    return nullptr;
}

inline void xmlFree(void* ptr) { (void)ptr; }

inline xmlNodePtr xmlAddChild(xmlNodePtr parent, xmlNodePtr child) {
    (void)parent; (void)child;
    return nullptr;
}

inline xmlNodePtr xmlNewText(const xmlChar* content) {
    (void)content;
    return nullptr;
}

inline void xmlNodeSetContent(xmlNodePtr node, const xmlChar* content) {
    (void)node; (void)content;
}

inline xmlChar* xmlNodeGetContent(xmlNodePtr node) {
    (void)node;
    return nullptr;
}

#define BAD_CAST (xmlChar*)

#endif  // LIBXML_TREE_STUB_H
