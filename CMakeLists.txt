CMAKE_MINIMUM_REQUIRED (VERSION 3.16)
PROJECT                (imu)

SET (ProjectName Project)
SET (TestsName   Tests)
SET (LibraryName ${CMAKE_PROJECT_NAME})
SET (CurrentPath ${CMAKE_CURRENT_SOURCE_DIR})

MACRO (LOG_ERROR msg)
    EXECUTE_PROCESS (COMMAND ${CMAKE_COMMAND} -E cmake_echo_color --red --bold ${msg})
ENDMACRO ()

SET  (ProjectIncludePath                  ${CurrentPath}/${ProjectName})
FILE (GLOB_RECURSE ProjectFilesAndFolders ${ProjectIncludePath}/*)

SET  (TestIncludePath                     ${CurrentPath}/${TestsName})
FILE (GLOB_RECURSE TestFilesAndFolders    ${TestIncludePath}/*)

MACRO (PARSE_SUBDIRECTORIES_PATHS search_directory paths)
    SET (directoryPaths "")
    FOREACH (subdirectoryPath ${search_directory})
        GET_FILENAME_COMPONENT (directoryPath ${subdirectoryPath} PATH)
        SET (directoryPaths ${directoryPaths} ${directoryPath})
    ENDFOREACH ()

    LIST (REMOVE_DUPLICATES directoryPaths)
    SET  (${paths} ${directoryPaths})
ENDMACRO ()

PARSE_SUBDIRECTORIES_PATHS ("${ProjectFilesAndFolders}" ProjectPathsLists)
PARSE_SUBDIRECTORIES_PATHS ("${TestFilesAndFolders}"    TestPathsLists)

SET (PackageTargets "")
FOREACH (PackageName IN LISTS PACKAGE_NAMES)
    FIND_PACKAGE (${PackageName} REQUIRED)
    LIST (APPEND PackageTargets ${PackageName}::${PackageName})
ENDFOREACH ()

FIND_PACKAGE               (GTest REQUIRED)

SOURCE_GROUP               (TREE                              ${ProjectIncludePath} PREFIX "" FILES ${ProjectFilesAndFolders})
ADD_LIBRARY                (${LibraryName}                    ${ProjectFilesAndFolders})
TARGET_INCLUDE_DIRECTORIES (${LibraryName} PUBLIC             ${ProjectIncludePath} ${ProjectPathsLists} ${TestPathsLists})
TARGET_COMPILE_FEATURES    (${LibraryName} PUBLIC cxx_std_17)
TARGET_LINK_LIBRARIES      (${LibraryName}                    ${PackageTargets})

SOURCE_GROUP               (TREE                              ${TestIncludePath} PREFIX "" FILES ${TestFilesAndFolders})
ADD_EXECUTABLE             (${TestsName}                      ${TestFilesAndFolders})
TARGET_INCLUDE_DIRECTORIES (${TestsName}   PRIVATE            ${TestIncludePath} ${ProjectPathsLists} ${TestPathsLists})
TARGET_LINK_LIBRARIES      (${TestsName}                      ${LibraryName} gtest::gtest ${PackageTargets})
TARGET_COMPILE_FEATURES    (${TestsName}   PUBLIC cxx_std_17)
