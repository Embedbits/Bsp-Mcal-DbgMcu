#======================== Unit tests configuration ============================#
# Unit tests of DbgMcu module. Registered in module CMakeLists.txt by
# UnitTesting_AddPath() and created by UnitTesting_Generate() in "UnitTest"
# build (see EmBi_Platform/CMake/UnitTesting/README.md).

get_filename_component(DBGMCU_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(MCAL_DIR   "${DBGMCU_DIR}/.." ABSOLUTE)

# The module uses the Rcc module (debug support clock DBGEN, mocked), the DBG has no
# interrupt. Tests of the read-back verification use the HW model of RegMem
# (register value which does not stay as written) - executed serially where the model
# runs in a thread. DBG (0x40015800) is inside of the peripheral region of RegMem.
UnitTesting_Add_Test(
    NAME            DbgMcu
    TEST_SOURCE     Test_DbgMcu.c
    UUT_SOURCES     ${DBGMCU_DIR}/DbgMcu.c
                    ${DBGMCU_DIR}/DbgMcu_Reg.c
    MOCK_HEADERS    ${MCAL_DIR}/Rcc/Rcc_Port.h
    INCLUDE_DIRS    ${DBGMCU_DIR}
                    ${MCAL_DIR}/Rcc
    LINK_LIBS       ut_RegMem                           # Registers in host memory
                    ut_CmsisHost                        # CMSIS core intrinsics on host
    FORCE_INCLUDES  ${UNIT_TESTING_CMSIS_HOST_HEADER}   # Replaces cmsis_gcc.h
    HOST_LIBS       Ral_Lib                             # ST LL compiled for host
    COVERAGE_EXCLUDE ".*/Ral/.*"
    RUN_SERIAL
)
