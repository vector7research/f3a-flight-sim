#include <gdextension_interface.h>

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/defs.hpp>
#include <godot_cpp/godot.hpp>

#include "f3a_sim_node.h"

using namespace godot;

static void initialize_f3a(ModuleInitializationLevel level) {
    if (level != MODULE_INITIALIZATION_LEVEL_SCENE) return;
    GDREGISTER_CLASS(F3ASim);
}

static void uninitialize_f3a(ModuleInitializationLevel) {}

extern "C" {
GDExtensionBool GDE_EXPORT f3a_sim_library_init(GDExtensionInterfaceGetProcAddress get_proc_address,
                                                const GDExtensionClassLibraryPtr library,
                                                GDExtensionInitialization* initialization) {
    GDExtensionBinding::InitObject init_obj(get_proc_address, library, initialization);
    init_obj.register_initializer(initialize_f3a);
    init_obj.register_terminator(uninitialize_f3a);
    init_obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
    return init_obj.init();
}
}
