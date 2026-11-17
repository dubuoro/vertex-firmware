# The model of spikes/motion-architecture, compiled unchanged: the planner and the generator.
set(MODEL ${CMAKE_CURRENT_LIST_DIR}/../../motion-architecture/src)
idf_component_register(SRCS main.cpp ${MODEL}/planner.cpp ${MODEL}/generator.cpp
                            ${MODEL}/part_timing.cpp
                       INCLUDE_DIRS ${MODEL}
                       REQUIRES esp_hw_support)
