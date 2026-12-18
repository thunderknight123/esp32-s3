# No REQUIRES on purpose: main then automatically depends on every component.
idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS ".")
