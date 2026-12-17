#pragma once
#include <string>

/* GLSL source text without its comments, so a name that only ever appears in a note cannot
   pass for the stage naming it (#1611). Cheap and once per shader load; the loader needs it
   to tell a dropped uniform from a mistyped one, which reflection alone cannot do. */
inline std::string glslStripComments(const std::string &src) {
    std::string out;
    out.reserve(src.size());
    for(size_t i = 0; i < src.size(); ) {
        if(src.compare(i, 2, "//") == 0) {
            while(i < src.size() && src[i] != '\n') { i++; }
        } else if(src.compare(i, 2, "/*") == 0) {
            const size_t end = src.find("*/", i + 2);
            i = (end == std::string::npos) ? src.size() : end + 2;
        } else {
            out.push_back(src[i++]);
        }
    }
    return out;
}

/* Does this code name IDENT as a whole identifier? A linker-dropped uniform is still named here;
   a typo is not. Two spellings get forgiven, because a false "typo" is a loud wrong alarm: an
   ARRAY asked as "lut[3]" matches `lut`, a block member as "Block.member" matches its member. */
inline bool glslNames(const std::string &code, const std::string &ident) {
    std::string n = ident;
    const size_t br = n.find('[');
    if(br != std::string::npos) { n.erase(br); }
    const size_t dot = n.rfind('.');
    if(dot != std::string::npos) { n.erase(0, dot + 1); }
    if(n.empty()) { return false; }
    auto isId = [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
            || (c >= '0' && c <= '9') || c == '_';
    };
    for(size_t i = 0; i + n.size() <= code.size(); ) {
        if(code.compare(i, n.size(), n) != 0) { i++; continue; }
        const size_t after = i + n.size();
        const bool edgeL = i > 0 && isId(code[i - 1]);
        const bool edgeR = after < code.size() && isId(code[after]);
        if(!edgeL && !edgeR) { return true; }
        i = after;
    }
    return false;
}
