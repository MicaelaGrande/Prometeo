import importlib.util
from pathlib import Path


def test_panel_declares_safe_vision_modes():
    path = Path(__file__).parents[1] / 'launch' / 'panel.launch.py'
    spec = importlib.util.spec_from_file_location('panel_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    launch = module.generate_launch_description()
    arguments = {action.name: action for action in launch.entities
                 if action.__class__.__name__ == 'DeclareLaunchArgument'}
    mode = arguments['vision_mode']
    assert mode.default_value[0].text == 'opencv'
    assert mode.choices == ['opencv', 'hybrid']
    assert 'python_yolo' in arguments


def _load_panel():
    path = Path(__file__).parents[1] / 'launch' / 'panel.launch.py'
    spec = importlib.util.spec_from_file_location('panel_launch_modes', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_opencv_does_not_require_yolo(monkeypatch):
    from launch import LaunchContext
    module = _load_panel()
    monkeypatch.setattr(module, 'get_package_share_directory',
                        lambda _: (_ for _ in ()).throw(AssertionError('unexpected lookup')))
    context = LaunchContext()
    context.launch_configurations.update(vision_mode='opencv', camara='true', vision='true')
    assert module.iniciar_hibrido(context) == []


def test_hybrid_requires_valid_python(tmp_path):
    import pytest
    from launch import LaunchContext
    module = _load_panel()
    context = LaunchContext()
    context.launch_configurations.update(vision_mode='hybrid', camara='true', vision='true',
                                         python_yolo=str(tmp_path / 'missing'))
    with pytest.raises(RuntimeError, match='Python de YOLO no encontrado'):
        module.iniciar_hibrido(context)


def test_hybrid_uses_one_process_and_separate_detections(tmp_path, monkeypatch):
    from launch import LaunchContext
    module = _load_panel()
    (tmp_path / 'models').mkdir()
    (tmp_path / 'models' / 'best.pt').touch()
    python = tmp_path / 'python3'
    python.write_text('')
    python.chmod(0o755)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(vision_mode='hybrid', camara='true', vision='true',
                                         python_yolo=str(python), ns='prometeo')
    actions = module.iniciar_hibrido(context)
    assert len(actions) == 1
    assert actions[0].__class__.__name__ == 'ExecuteProcess'
    assert module.iniciar_hibrido(context)[0].condition is None


def test_hybrid_is_not_started_if_camera_disabled():
    from launch import LaunchContext
    module = _load_panel()
    context = LaunchContext()
    context.launch_configurations.update(vision_mode='hybrid', camara='false', vision='true')
    assert module.iniciar_hibrido(context) == []
