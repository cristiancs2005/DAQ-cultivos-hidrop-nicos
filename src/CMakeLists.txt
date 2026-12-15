# =============================================================================
# Componente principal del firmware: sólo main.c. Las librerías de lib/ las
# compila PlatformIO por su cuenta y las enlaza con este componente.
# =============================================================================
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS ".")
