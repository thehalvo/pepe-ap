#ifndef HPDF_STUB_H
#define HPDF_STUB_H

typedef void* HPDF_Doc;
typedef void* HPDF_Page;
typedef void* HPDF_Font;
typedef unsigned int HPDF_STATUS;
typedef float HPDF_REAL;
typedef unsigned int HPDF_UINT;

#define HPDF_OK 0

inline HPDF_Doc HPDF_New(void* error_fn, void* user_data) {
    (void)error_fn; (void)user_data;
    return nullptr;
}

inline void HPDF_Free(HPDF_Doc doc) { (void)doc; }

inline HPDF_Page HPDF_AddPage(HPDF_Doc doc) { (void)doc; return nullptr; }

inline HPDF_STATUS HPDF_Page_SetWidth(HPDF_Page page, HPDF_REAL width) {
    (void)page; (void)width; return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_SetHeight(HPDF_Page page, HPDF_REAL height) {
    (void)page; (void)height; return HPDF_OK;
}

inline HPDF_Font HPDF_GetFont(HPDF_Doc doc, const char* font_name, const char* encoding) {
    (void)doc; (void)font_name; (void)encoding;
    return nullptr;
}

inline HPDF_STATUS HPDF_Page_SetFontAndSize(HPDF_Page page, HPDF_Font font, HPDF_REAL size) {
    (void)page; (void)font; (void)size;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_BeginText(HPDF_Page page) { (void)page; return HPDF_OK; }
inline HPDF_STATUS HPDF_Page_EndText(HPDF_Page page) { (void)page; return HPDF_OK; }

inline HPDF_STATUS HPDF_Page_TextOut(HPDF_Page page, HPDF_REAL x, HPDF_REAL y, const char* text) {
    (void)page; (void)x; (void)y; (void)text;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_MoveTextPos(HPDF_Page page, HPDF_REAL x, HPDF_REAL y) {
    (void)page; (void)x; (void)y;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_ShowText(HPDF_Page page, const char* text) {
    (void)page; (void)text;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_SaveToFile(HPDF_Doc doc, const char* filename) {
    (void)doc; (void)filename;
    return HPDF_OK;
}

inline HPDF_REAL HPDF_Page_GetWidth(HPDF_Page page) { (void)page; return 612.0f; }
inline HPDF_REAL HPDF_Page_GetHeight(HPDF_Page page) { (void)page; return 792.0f; }

inline HPDF_STATUS HPDF_Page_SetLineWidth(HPDF_Page page, HPDF_REAL width) {
    (void)page; (void)width;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_MoveTo(HPDF_Page page, HPDF_REAL x, HPDF_REAL y) {
    (void)page; (void)x; (void)y;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_LineTo(HPDF_Page page, HPDF_REAL x, HPDF_REAL y) {
    (void)page; (void)x; (void)y;
    return HPDF_OK;
}

inline HPDF_STATUS HPDF_Page_Stroke(HPDF_Page page) { (void)page; return HPDF_OK; }

inline HPDF_REAL HPDF_Page_TextWidth(HPDF_Page page, const char* text) {
    (void)page; (void)text;
    return 100.0f;
}

#endif  // HPDF_STUB_H
