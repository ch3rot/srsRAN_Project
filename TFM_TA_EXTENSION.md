# Extensión de Timing Advance para el TFM

Esta rama incorpora la métrica E2SM-KPM por UE `MNC.UE-TimingAdvance`.

- **Semántica:** avance temporal acumulado que inicia con el comando enviado en
  el RAR y se actualiza con las correcciones MAC CE posteriores.
- **Unidad publicada:** nanosegundos enteros.
- **Ruta de datos:** el gestor de TA del planificador alimenta las métricas del
  scheduler y el proveedor E2SM-KPM de la DU publica el valor en informes KPM.
- **Pruebas de código:** `tests/unittests/scheduler/ue_scheduling/ta_manager_test.cpp`
  y `tests/unittests/e2/e2sm_kpm_meas_provider_metrics_test.cpp`.

Los commits de la extensión son `7f95e9db69`, `82c082a0e3` y `975e3003d1`; el
estado final de la rama se completa con el commit posterior que integra la
acumulación en el planificador.

Los directorios `build*` son locales y están excluidos de Git. Para utilizar
esta rama debe configurarse y compilarse srsRAN Project siguiendo su guía
oficial; el binario de la DU debe proceder de esta rama.
