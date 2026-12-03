from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(packages=["nav_gui"], package_dir={"": "src"},
                                 package_data={"nav_gui": ["templates/*.html", "static/*.*", "static/css/*",
                                                           "static/js/*", "static/vendor/leaflet-1.9.4/*",
                                                           "static/vendor/leaflet-1.9.4/images/*"]}))
