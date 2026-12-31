from pathlib import Path
from setuptools import setup, find_packages

# Preserve relative YAML references in the installed share directory.
asset_data = [(str(Path('share/detecting') / path.parent), [str(path)])
              for path in sorted(Path('assets').rglob('*')) if path.is_file()]
setup(name="detecting", version="0.1.0", packages=find_packages(),
      data_files=[("share/ament_index/resource_index/packages", ["resource/detecting"]),
                  ("share/detecting", ["package.xml", "README.md"])] + asset_data,
      install_requires=["setuptools"], zip_safe=False,
      maintainer="VANGUARD CCTV team", maintainer_email="maintainer@example.com",
      description="Single CCTV integration lab", license="LicenseRef-Project-Internal",
      entry_points={"console_scripts": ["detecting_node = detecting.node:main"]})
