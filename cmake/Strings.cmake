# Turn res/strings/*.json into a Slint global and a C++ table. Every language must
# define the same keys. Russian comes first and is the default.
file(GLOB translations CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/res/strings/*.json")
list(REMOVE_ITEM translations "${CMAKE_CURRENT_SOURCE_DIR}/res/strings/ru.json")
list(PREPEND translations "${CMAKE_CURRENT_SOURCE_DIR}/res/strings/ru.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${translations})

set(keys)
set(languages "")
set(table "")
set(properties "")
set(setters "")
foreach(path IN LISTS translations)
  get_filename_component(code "${path}" NAME_WE)
  file(READ "${path}" json)
  string(JSON count LENGTH "${json}")
  math(EXPR last "${count}-1")
  set(names)
  set(row "")
  foreach(i RANGE ${last})
    string(JSON key MEMBER "${json}" ${i})
    if(NOT key MATCHES "^[a-z][a-z0-9_]*$")
      message(FATAL_ERROR "${path}: invalid key ${key}")
    endif()
    string(JSON text GET "${json}" "${key}")
    string(REPLACE "\\" "\\\\" text "${text}")
    string(REPLACE "\"" "\\\"" text "${text}")
    string(REPLACE "\n" "\\n" text "${text}")
    list(APPEND names ${key})
    string(APPEND row "    \"${text}\",\n")
    if(key STREQUAL "language_name")
      string(APPEND languages "    {\"${code}\",\"${text}\"},\n")
    endif()
    if(code STREQUAL "ru")
      string(APPEND properties "    in property <string> ${key}: \"${text}\";\n")
      string(APPEND setters "    global.set_${key}(tr(S::${key}));\n")
    endif()
  endforeach()
  if(code STREQUAL "ru")
    set(keys ${names})
  elseif(NOT "${names}" STREQUAL "${keys}")
    set(missing ${keys})
    list(REMOVE_ITEM missing ${names})
    set(unknown ${names})
    list(REMOVE_ITEM unknown ${keys})
    message(FATAL_ERROR "${path}: missing keys [${missing}], unknown keys [${unknown}]")
  endif()
  string(APPEND table "  {\n${row}  },\n")
endforeach()
list(LENGTH keys count)
list(JOIN keys ",\n    " enumerators)

file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/ui_strings.slint" @ONLY CONTENT
"// Generated from res/strings/*.json
export global Strings {
@properties@    pure callback fmt(string, string, string) -> string;
}
")
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/ui_strings.hpp" @ONLY CONTENT
"// Generated from res/strings/*.json
#pragma once
namespace app {
enum class S {
    @enumerators@
};
struct Language { const char* code; const char* name; };
inline constexpr Language languages[]{
@languages@};
inline constexpr const char* translations[][@count@]{
@table@};
const char* tr(S);
template<class Global> void fillStrings(const Global& global) {
@setters@}
}
")
