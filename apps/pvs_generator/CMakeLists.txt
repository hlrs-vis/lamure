############################################################
# CMake Build Script for the pvs_generator executable

link_directories(${SCHISM_LIBRARY_DIRS})

find_package(FREEGLUT REQUIRED)

include_directories(${PVS_COMMON_INCLUDE_DIR}
                    ${PVS_PREPROCESSING_INCLUDE_DIR}
					${REND_INCLUDE_DIR} 
                    ${COMMON_INCLUDE_DIR}
                    ${GLUT_INCLUDE_DIR}
                    ${FREEIMAGE_INCLUDE_DIR}
			        ${LAMURE_CONFIG_DIR}
                    
  ${FREEGLUT_INCLUDE_DIRS}
)

include_directories(SYSTEM ${SCHISM_INCLUDE_DIRS}
						   ${Boost_INCLUDE_DIR})

link_directories(${SCHISM_LIBRARY_DIRS})

InitApp(${CMAKE_PROJECT_NAME}_pvs_generator)

############################################################
# Libraries

target_link_libraries(${PROJECT_NAME}
    ${PROJECT_LIBS}
    ${PVS_COMMON_LIBRARY}
    ${PVS_PREPROCESSING_LIBRARY}
    ${REND_LIBRARY}
    ${OpenGL_LIBRARIES} 
    ${GLUT_LIBRARY}
    ${Boost_FILESYSTEM_LIBRARY}
    ${FREEIMAGE_LIBRARY}
    ${FREEIMAGEPLUS_LIBRARY}
    ${GLFW_LIBRARIES}
    -lfreetype
    optimized ${SCHISM_GL_UTIL_LIBRARY}
    optimized ${SCHISM_CORE_LIBRARY} #debug ${SCHISM_CORE_LIBRARY_DEBUG}
    optimized ${SCHISM_GL_CORE_LIBRARY} #debug ${SCHISM_GL_CORE_LIBRARY_DEBUG}
    optimized ${SCHISM_GL_UTIL_LIBRARY} #debug ${SCHISM_GL_UTIL_LIBRARY_DEBUG}
${OSG_LIBRARIES}
    ${E57_LIBRARY}
    ${XERCESC_LIBRARIES}
    FreeGLUT::freeglut
    )

add_dependencies(${PROJECT_NAME} lamure_pvs_preprocessing lamure_common FreeGLUT::freeglut)

MsvcPostBuild(${PROJECT_NAME})
