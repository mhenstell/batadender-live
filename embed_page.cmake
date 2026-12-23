# Writes the control page (IN) as a C++ header (OUT) defining kPage. The page goes in raw string
# literals of at most 8000 bytes each, joined by the compiler, so no compiler's limit on one
# literal's length is reached.
file(READ "${IN}" page)
string(FIND "${page}" ")PAGE\"" bad)
if(NOT bad EQUAL -1)
  message(FATAL_ERROR "${IN} contains )PAGE\", which would end the string literal early")
endif()
string(LENGTH "${page}" len)
set(out "// Generated from web/index.html by embed_page.cmake. Do not edit.\n#pragma once\nstatic const char kPage[] =\n")
set(pos 0)
while(pos LESS len)
  string(SUBSTRING "${page}" ${pos} 8000 chunk)
  string(APPEND out "R\"PAGE(${chunk})PAGE\"\n")
  math(EXPR pos "${pos} + 8000")
endwhile()
string(APPEND out ";\n")
file(WRITE "${OUT}" "${out}")
