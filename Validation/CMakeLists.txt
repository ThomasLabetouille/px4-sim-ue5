# Mini-QTG: runs the SimCore model on the conditions extracted from a real flight (Tools/qtg/run_qtg.py).
add_executable(simcore_qtg apps/simcore_qtg.cpp)
target_link_libraries(simcore_qtg PRIVATE simcore thirdparty_headers px4sim_options)
