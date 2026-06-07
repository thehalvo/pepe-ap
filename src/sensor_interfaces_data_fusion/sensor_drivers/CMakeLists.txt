# Add source files to parent library
target_sources(sensor_fusion
    PRIVATE
    sample_air_data_sensor.cpp
    sample_inertial_sensor.cpp
    air_data_sensor_driver.cpp
    gps_sensor_driver.cpp
    pitot_static_driver.cpp
    ins_sensor_driver.cpp
    frozen_pitot_detector.cpp
    frozen_pitot_physics_validator.cpp
    radio_altimeter_driver.cpp
    mems_ins_dal_qualification.cpp
)
