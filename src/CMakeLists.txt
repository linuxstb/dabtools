set(viterbi_sources
  viterbi_spiral.c
  viterbi_spiral_sse16.c
)

set(dab2eti_sources
  dab2eti.c
  dab.c
  dab_tables.c
  depuncture.c
  fic.c
  input_sdr.c
  input_wf.c
  misc.c
  sdr_fifo.c
  sdr_sync.c
  wf_maths.c
  wf_prstables.c
  wf_sync.c
  ${viterbi_sources}
)

add_executable(dab2eti ${dab2eti_sources})

target_link_libraries(dab2eti
  ${librtlsdr_LIBRARIES}
  ${fftw3_LIBRARIES}
  -lpthread
  -lm
)

add_executable(eti2mpa eti2mpa.c)

install(TARGETS dab2eti eti2mpa RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
