#pragma once
#include "ui_strings.hpp"
#include <atomic>
#include <iterator>
#include <string>
#include <string_view>

namespace desktop {
// Background jobs also report localized errors.
inline std::atomic<size_t> activeLanguage{};

inline const char* tr(S key) {return translations[activeLanguage][size_t(key)];}

inline std::string format(std::string text,std::initializer_list<std::string> values) {
    std::string result;
    for (size_t i=0;i<text.size();++i) {
        if (text[i]=='{' && i+2<text.size() && text[i+2]=='}' && text[i+1]>='0' && size_t(text[i+1]-'0')<values.size()) {
            result+=values.begin()[text[i+1]-'0'];i+=2;
        } else result+=text[i];
    }
    return result;
}
inline std::string piece(std::string value) {return value;}
template<class T> requires std::is_arithmetic_v<T> std::string piece(T value) {return std::to_string(value);}
template<class... Args> requires (sizeof...(Args)>0) std::string tr(S key,const Args&... args) {
    return format(tr(key),{piece(args)...});
}
inline size_t findLanguage(std::string_view code) {
    for (size_t i=0;i<std::size(languages);++i) if (code==languages[i].code) return i;
    return 0;
}
}
