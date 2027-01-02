"""관제와 AMR이 같은 ROS 2 생성 규칙을 사용하도록 공유하는 ament_python 빌드 코드.

메시지 이름을 바꾸면 다른 장비가 기존 토픽에서 타입을 찾을 수 없다. 따라서 각 패키지의
원본 명세와 ROS 이름을 그대로 생성기에 전달한다. 빌드한 파일은 설치 공간에서만 읽는다.
"""

from pathlib import Path
from shutil import copy2, rmtree


def generate_interfaces(command, package_name, interfaces, dependencies):
    """setuptools가 준비한 컴파일러와 설치 경로로 원본 ROS 2 타입을 빌드한다."""
    # colcon list가 setup.py에서 메타데이터만 읽을 때는 ROS 생성기를 불러오지 않는다.
    # 실제 빌드 시 현재 셸에서 선택한 ROS 배포판의 헤더와 라이브러리를 찾아 사용한다.
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    import numpy
    from rosidl_cli.command.generate.api import generate

    generated = Path(command.build_temp).resolve() / "rosidl" / package_name
    # 한 타입을 삭제하거나 이름을 바꾼 뒤 다시 빌드해도 이전 서비스의 지원 코드가
    # 새 패키지로 링크되지 않도록 이 빌드가 소유한 중간 결과만 다시 생성한다.
    if generated.is_dir():
        rmtree(generated)
    # 같은 패키지에서 참조하는 메시지를 모두 전달한다. 예를 들어 MissionState는 Target 배열을 가진다.
    # 서비스 이벤트, 시각과 헤더처럼 다른 패키지에서 가져오는 타입도 해시 계산에 포함한다.
    referenced = dict.fromkeys((*dependencies, "std_msgs", "builtin_interfaces"))
    shares = [get_package_share_directory(name) for name in referenced]
    supports = ("introspection_c", "fastrtps_c")
    generate(package_name=package_name, interface_files=[f"{Path.cwd()}:{f}" for f in interfaces],
             include_paths=shares, output_path=generated, types=["c", "py"],
             typesupports=["c", *supports])

    # ros2 interface show는 원본 msg/srv를 사용하고, 다른 ROSIDL 패키지에서 이 타입을
    # 참조할 때에는 IDL과 타입 설명의 해시를 참조한다. 둘 다 같은 빌드에서 나온 파일이다.
    install_root = Path(command.get_finalized_command("install").install_data)
    share = install_root / "share" / package_name
    for spec in interfaces:
        relative = Path(spec).with_suffix(".idl")
        destination = share / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        copy2(generated / "c" / "tmp" / relative, destination)
        copy2(generated / "c" / relative.with_suffix(".json"), destination.with_suffix(".json"))

    # 생성된 헤더는 패키지 이름으로 서로를 참조한다. 생성기별로 출력 디렉터리가
    # 다르므로 빌드 공간에만 include 경로를 만들고 원본 msg/srv와 분리한다.
    for kind in ("c", *supports):
        include = generated / "include" / kind
        include.mkdir(parents=True, exist_ok=True)
        link = include / package_name
        if not link.exists():
            link.symlink_to(generated / kind, target_is_directory=True)
        command.compiler.add_include_dir(str(include))

    prefix = Path(get_package_prefix("rosidl_runtime_c"))
    command.compiler.add_include_dir(numpy.get_include())
    for name in (
        *referenced, "rosidl_runtime_c", "rosidl_runtime_cpp", "rosidl_typesupport_interface",
        "rosidl_typesupport_c", "rosidl_typesupport_fastrtps_c", "rosidl_typesupport_fastrtps_cpp",
        "rosidl_typesupport_introspection_c", "fastcdr", "rcutils", "rmw",
    ):
        command.compiler.add_include_dir(str(prefix / "include" / name))

    # rclpy가 선택한 DDS 구현에 따라 실행 중에 해당 이름의 라이브러리를 찾는다.
    # colcon은 lib에 설치된 공유 라이브러리를 확인해 환경 설정 경로를 등록한다.
    lib = install_root / "lib"
    # 시스템의 정적 Fast CDR과 ROS가 사용하는 공유 Fast CDR의 버전이 다를 수 있다.
    # ROS 헤더로 만든 직렬화 코드는 같은 배포판의 라이브러리에 우선 연결한다.
    command.compiler.set_library_dirs([str(lib), str(prefix / "lib"), *command.compiler.library_dirs])

    def build_library(section, suffix, pattern, libraries):
        sources = [str(path) for path in (generated / section).rglob(pattern)]
        objects = command.compiler.compile(sources, output_dir=command.build_temp)
        name = f"{package_name}__{suffix}"
        external = [f"{dep}__{suffix}" for dep in dependencies]
        command.compiler.link_shared_object(
            objects, str(lib / f"lib{name}.so"), libraries=[*libraries, *external],
            target_lang=command.compiler.detect_language(sources),
        )
        return name

    # C 메시지 메모리와 Python 변환은 모든 미들웨어가 공유한다. Fast DDS는 직렬화
    # 코드를, Cyclone DDS는 introspection 정보를 사용한다. 두 경로 모두 같은 IDL이다.
    runtime = build_library("c", "rosidl_generator_c", "*.c", ["rosidl_runtime_c"])
    dispatch = build_library("c", "rosidl_typesupport_c", "*.cpp", [runtime, "rosidl_typesupport_c"])
    build_library("introspection_c", "rosidl_typesupport_introspection_c", "*.c",
                  [runtime, "rosidl_typesupport_introspection_c"])
    build_library("fastrtps_c", "rosidl_typesupport_fastrtps_c", "*.cpp",
                  [runtime, "rosidl_typesupport_fastrtps_c", "fastcdr"])

    # Python은 rosidl_generator_py가 정한 이름으로 확장 모듈을 찾는다.
    # __init__.py와 생성된 클래스도 함께 설치해야 from ...srv import가 동작한다.
    python = generated / "py"
    for source in python.glob("*/*.py"):
        destination = Path(command.build_lib) / package_name / source.relative_to(python)
        destination.parent.mkdir(parents=True, exist_ok=True)
        copy2(source, destination)
    extension, = command.extensions
    extension.sources = [str(path) for path in python.glob("*/*_s.c")]
    extension.sources.append(str(python / f"_{package_name}_s.ep.rosidl_typesupport_c.c"))
    extension.libraries = [
        runtime, dispatch, "rosidl_runtime_c",
        *(f"{dep}__rosidl_generator_py" for dep in dependencies),
    ]
