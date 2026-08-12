file(REMOVE_RECURSE
  "CMakeFiles/proto_gen"
  "generated/nanopb/demo_message.pb.c"
  "generated/nanopb/demo_message.pb.h"
  "generated/nanopb/message.pb.c"
  "generated/nanopb/message.pb.h"
  "generated/python/demo_message_pb2.py"
  "generated/python/message_pb2.py"
)

# Per-language clean rules from dependency scanning.
foreach(lang )
  include(CMakeFiles/proto_gen.dir/cmake_clean_${lang}.cmake OPTIONAL)
endforeach()
