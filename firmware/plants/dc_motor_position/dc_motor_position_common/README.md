# Position measurement filter output

The shared motor firmware reads this plant's generated filter from
`src/generated_measurement_filter/GeneratedMeasurementFilter.h`. With no generated
position filter, the filtered angle channel passes the encoder angle through.
The velocity plant's generated filter is never selected for position firmware.
