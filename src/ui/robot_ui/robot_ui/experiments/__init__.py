"""Independent experiment views for the console."""

from .camera_local_map import create_page as camera_local_map
from .custom import create_page as custom


# Display order in the selector. Factories build views, not running experiments.
PROJECTS = (
    ('相机局部建图（预留）', camera_local_map),
    ('自定义实验（预留）', custom),
)
