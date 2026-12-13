import os, re
import logging
from   conan.tools.scm import Git

class ConanPackages:
    def __parse (self, package):
        package_component = (re.split('[/]', package))
        return { 'name' : package_component[0], 'version' : package_component[1] }

    def __create_folder_download (self, path : str):
        logging.info ('Create download folder')
        if not os.path.isdir (path):
            os.mkdir (path)
        os.chdir (path)

    def __create (self, name: str, version: str):
        logging.info ('Create package')
        self.run ('conan create . --name ' + name + ' --version ' + version)

    def __clone_repo (self, name: str, version: str, repo_path: str, repo_url: str):
        logging.info ('Clone repo')

        repoUrl = repo_url + '/' + name + '.git'
        logging.info (f'url: {repoUrl}')

        os.chdir (repo_path)
        package_path = repo_path + '/' + name
        logging.info (f'package_path: {package_path}')
        if not os.path.isdir (package_path):
            git = Git (self)
            git.clone    (url = repoUrl, target = name)
            git.folder = name 
            git.checkout (commit = 'tags/' + version)

        os.chdir (package_path)

    def install (self, download_path: str, repo_url: str, packages: list):
        logging.basicConfig (level=logging.INFO)
        logging.info        ('Install')

        ConanPackages.__create_folder_download (self, download_path)
        package_names = []
        for package in packages:
            package_component = ConanPackages.__parse (self, package)
            ConanPackages.__clone_repo                (self, package_component ['name'], package_component ['version'], download_path, repo_url)
            ConanPackages.__create                    (self, package_component ['name'], package_component ['version'])
            package_names.append (package_component ['name'])
