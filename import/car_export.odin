package main

import "core:reflect"
import "core:strings"
import sim "../sim"

// cars/<car>/car.forms holds the car's fields that are the same on every surface, then takes in damage.forms, the
// table every car shares. Each surface's file gives its own (car ...) form first and then takes car.forms in, so a
// read finds the surface's value before the shared one.
car_forms :: proc(cars: [len(SURFACES)]sim.Car, notes: map[string]string) -> (shared: string, surfaces: [len(SURFACES)]string) {
	shared_keys, own_keys := make([dynamic]string, context.temp_allocator), make([dynamic]string, context.temp_allocator)
	for name in reflect.struct_field_names(sim.Car) {
		key := kebab(name)
		if key == "damage" do continue
		texts: [len(SURFACES)]string
		for car, surface in cars {
			builder := strings.builder_make(context.temp_allocator)
			write_forms_fields(&builder, car, {key})
			texts[surface] = strings.to_string(builder)
		}
		same := texts[1] == texts[0] && texts[2] == texts[0]
		append(same ? &shared_keys : &own_keys, key)
	}
	builder := strings.builder_make(context.temp_allocator)
	write_forms_fields(&builder, cars[0], shared_keys[:], notes)
	strings.write_string(&builder, "(from \"../../damage.forms\" :car)\n")
	shared = strings.to_string(builder)
	for car, surface in cars {
		builder = strings.builder_make(context.temp_allocator)
		if len(own_keys) > 0 do write_forms_fields(&builder, car, own_keys[:], notes)
		strings.write_string(&builder, "(from \"car.forms\" :car)\n")
		surfaces[surface] = strings.to_string(builder)
	}
	return
}

// The damage table every car shares, as (car :damage ...).
damage_forms :: proc(car: sim.Car) -> string {
	builder := strings.builder_make(context.temp_allocator)
	write_forms_fields(&builder, car, {"damage"})
	return strings.to_string(builder)
}
