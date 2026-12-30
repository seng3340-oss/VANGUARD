from setuptools import setup, find_packages
setup(name="detecting", version="0.1.0", packages=find_packages(),
      data_files=[("share/ament_index/resource_index/packages", ["resource/detecting"]),
                  ("share/detecting", ["package.xml", "README.md"])],
      install_requires=["setuptools"], zip_safe=False,
      maintainer="VANGUARD CCTV team", maintainer_email="maintainer@example.com",
      description="Single CCTV integration lab", license="LicenseRef-Project-Internal",
      entry_points={"console_scripts": ["detecting_node = detecting.node:main", "cctv_equipment_test = detecting.equipment_test:main"]})
