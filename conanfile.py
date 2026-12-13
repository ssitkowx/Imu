import os
from   conan             import ConanFile
from   conan_packages    import ConanPackages
from   conan.tools.files import copy
from   conan.tools.cmake import CMake, cmake_layout

class Conan (ConanFile):
    author          = 'ssitkowx'
    name            = 'imu'
    version         = '1.6'
    license         = 'freeware'
    repo_url        = 'https://github.com/ssitkowx'
    description     = 'General class for gpio'
    settings        = 'os', 'compiler', 'build_type', 'arch'
    options         = { "shared": [True, False] }
    default_options = { "shared": False         }
    generators      = 'CMakeDeps', 'CMakeToolchain'
    exports         = 'conan_packages.py'
    packages        = ["utils/1.6", "i2c/1.6", "rtos/1.6", "logger/1.6", "loggerhw/1.6"]
    requires        = ['gtest/cci.20210126'] + packages
    conan_home      = os.environ.get ('CONAN_HOME', os.path.expanduser ('~/.conan2'))
    download_path   = os.path.join (conan_home, 'download')

    def layout (self):
        cmake_layout (self)

    def build (self):
        if self.settings.os == 'Linux' and self.settings.compiler == 'gcc':
            cmake = CMake (self)
            package_names = [package.split('/', 1)[0] for package in self.packages]
            cmake.configure (variables = { 'PACKAGE_NAMES' : ';'.join (package_names) })
            cmake.build     ()
        else:
            raise Exception (f'Unsupported platform: {self.settings.os} or compiler: {self.settings.compiler}')

    def source (self):
        ConanPackages.install (self, self.download_path, self.repo_url, self.packages)

    def package (self):
        copy (self, '*.h'  , src = os.path.join (self.source_folder, 'Project'), dst = os.path.join (self.package_folder, "include"), keep_path = False)
        copy (self, '*.hpp', src = os.path.join (self.source_folder, 'Project'), dst = os.path.join (self.package_folder, "include"), keep_path = False)
        copy (self, '*.hxx', src = os.path.join (self.source_folder, 'Project'), dst = os.path.join (self.package_folder, "include"), keep_path = False)
        copy (self, '*.a'  , src = self.build_folder                           , dst = os.path.join (self.package_folder, "lib")    , keep_path = False)

    def package_info (self):
        self.cpp_info.libs = [self.name]

    def export_sources (self):
        copy (self, 'CMakeLists.txt', self.recipe_folder, self.export_sources_folder)
        copy (self, 'Tests/*.hpp'   , self.recipe_folder, self.export_sources_folder)
        copy (self, 'Tests/*.hxx'   , self.recipe_folder, self.export_sources_folder)
        copy (self, 'Tests/*.cxx'   , self.recipe_folder, self.export_sources_folder)
        copy (self, 'Project/*.h'   , self.recipe_folder, self.export_sources_folder)
        copy (self, 'Project/*.hpp' , self.recipe_folder, self.export_sources_folder)
        copy (self, 'Project/*.cpp' , self.recipe_folder, self.export_sources_folder)
