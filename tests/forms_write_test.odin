package tests

import "core:strings"
import "core:testing"
import importer "../import"
import forms "../vendor/forms/libforms/src"
import sim "../sim"

Sample_Stop :: struct {
	stiffness: f32,
}

Sample_Side :: enum {
	Left_Side,
	Right_Side,
}

Sample :: struct {
	inverse_mass: f32,
	point:        [3]f32,
	steered:      bool,
	count:        int,
	side:         Sample_Side,
	stop:         Maybe(Sample_Stop),
	limit:        Maybe(f32),
	gear:         sim.Gear,
	target:       sim.Damage_Target,
	pressures:    [Sample_Side]f32,
	turn:         matrix[2, 2]f32,
	built:        f32 `forms:"-"`,
}

@(test)
forms_writer_text :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	sample := Sample {
		inverse_mass = 0.000714,
		point        = {0.38, -1.13, 1.0 / 3.0},
		steered      = true,
		count        = 4,
		side         = .Right_Side,
		stop         = Sample_Stop{5000},
		gear         = sim.Forward_Gear{2},
		target       = sim.Corner.Front_Left,
		pressures    = {.Left_Side = 1e7, .Right_Side = 0},
		turn         = {1, 2, 3, 4},
		built        = 9,
	}
	notes := make(map[string]string, context.temp_allocator)
	notes["pressures.right-side"] = "kept from the data"
	builder := strings.builder_make(context.temp_allocator)
	importer.write_forms(&builder, sample, notes)
	expected := `(sample
  :inverse-mass 0.000714
  :point (0.38 -1.13 0.33333334)
  :steered true
  :count 4
  :side right-side
  :stop (sample-stop
    :stiffness 5000)
  :limit none
  :gear (forward-gear
    :index 2)
  :target (corner front-left)
  :pressures (pressures
    :left-side 1e+07
    ; kept from the data
    :right-side 0)
  :turn (1 2 3 4))
`
	testing.expect_value(test, strings.to_string(builder), expected)
}

@(test)
forms_writer_takes_a_whole_car :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car: sim.Car
	builder := strings.builder_make(context.temp_allocator)
	importer.write_forms(&builder, car)
	text := strings.to_string(builder)
	testing.expect(test, strings.has_prefix(text, "(car"))
	testing.expect(test, !strings.contains(text, ":work "))
	testing.expect(test, strings.contains(text, ":front-left (wheel"))
}

Sample_Route :: struct {
	name:   string,
	splits: []f32,
	stops:  []Sample_Stop,
}

@(test)
forms_writer_quotes_text_and_lists_slices :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	builder := strings.builder_make(context.temp_allocator)
	importer.write_forms(&builder, Sample_Route{`a "quoted" \ name`, {1.5, 2}, {{3}, {4}}})
	expected := `(sample-route
  :name "a \"quoted\" \\ name"
  :splits (1.5 2)
  :stops (
    (sample-stop
      :stiffness 3)
    (sample-stop
      :stiffness 4)))
`
	testing.expect_value(test, strings.to_string(builder), expected)
	file := forms.read_text("route", strings.clone_to_cstring(strings.to_string(builder), context.temp_allocator))
	defer forms.close(file)
	testing.expect_value(test, string(forms.find_text(file, "name")), `a "quoted" \ name`)
}
