import numpy as np
import copy
from typing import Any
"""
    In a YAML file, data is structured hierarchically using indentation.
    Each level of indentation represents a nesting level.
    For example, the keys at nesting level 1 are directly under the root key.

"""
  
def get_nested_value_with_check(data: dict, key_path: str, expected_type: type):

    """
    Returns the value corresponding to a nested key path in a dictionary,
    written under the form "key:subkey:subsubkey"...
    while checking its type.

    :param data: dict loaded from yaml.full_load()
    :param key_path: key path in the form "key:subkey:subsubkey"
    :param expected_type: expected Python type (e.g., int, float, str, dict, list...)
    :return: value found
    :raises ValueError: if the key path does not exist
    :raises KeyError: if the value is not of the expected type
    """
    keys = key_path.split(":")
    current = data

    # Traverse the dictionary following the key path
    for key in keys:
        if isinstance(current, dict) and key in current:
            current = current[key]
        else:
            raise ValueError(
                f"Missing key in the path '{key_path}' (stuck at '{key}')"
            )

    # Check if the value is of the expected type
    if not isinstance(current, expected_type):
        raise KeyError(
            f"Value found for '{key_path}' is of type {type(current).__name__}, "
            f"expected: {expected_type.__name__}"
        )

    return current


def get_nested_value(data: dict, path: str) -> Any:
    """Traverse nested dictionaries using a custom separator (e.g. 'info:name').""" 
    if not path:  # handle empty string or None
        return data
    keys = path.split(":")
    for k in keys:
        if not isinstance(data, dict) or k not in data:
            raise KeyError(f"Missing key '{k}' in nested path '{path}'")
        data = data[k]
    return data



def build_object_with_type_validation(
    yaml_data: dict,
    root_key: str,
    target_class: type,
    fixed_schema: dict,
    fixed_mapping: dict = None,
    dynamic_groups: list[dict] = None,
    segment_groups: list[dict] = None
):
    """
    Build an object from YAML with nested keys, dynamic groups, and full type validation.

    Args:
        yaml_path: path to YAML file
        root_key: top-level key in YAML
        target_class: class to instantiate
        fixed_schema: mapping YAML key (':' path) -> expected Python type
        fixed_mapping: mapping YAML key (':' path) -> class attribute
        dynamic_groups: list of dicts, each describing a dynamic group:
            {
                "path": "data:points",
                "prefix": "donne_",
                "fields": {
                    "x": float,
                    "y": float,
                    "z": float
                },
                "attr": "coordinates"
            }
        segment_groups: 
            {
                 "path": "data:points",
                 "target_segment_class": "type",
                 "fields" : { "length":("length:float"),"mass":("mass",float),"cg":("cg",float),"rgy":("rgyr",float)}
    
    Key path separator: (':')
    """
    if not root_key:
       data = yaml_data
    else:
       if root_key not in yaml_data:
           raise KeyError(f"Root key '{root_key}' not found in YAML")
       data = yaml_data.get(root_key, {})

    fixed_mapping = fixed_mapping or {}
    dynamic_groups = dynamic_groups or []
    segment_groups = segment_groups or []

    # --- 1. Fixed fields (with type validation) ---
    fixed_values = {}
    for key, expected_type in fixed_schema.items():
        try:
            value = get_nested_value(data, key)
        except KeyError as e:
            raise KeyError(f"Missing fixed key '{key}'") from e

        if not isinstance(value, expected_type):
            raise TypeError(
                f"Key '{key}' must be of type {expected_type.__name__}, "
                f"but got {type(value).__name__} with value {value!r}"
            )
        attr_mapping = fixed_mapping.get(key, key.split(":")[-1])
        fixed_values[attr_mapping] = value
   
    # --- 2. Dynamic groups (with per-field type validation) ---
    for group in dynamic_groups:
        path = group.get("path") or "" # <- ✅ allow empty
        prefix = group["prefix"]
        fields_schema = group["fields"]  # dict of field -> type
        attr_name = group["attr_name"]

        subdata = get_nested_value(data, path)
        if not isinstance(subdata, dict):
            raise TypeError(f"Dynamic group path '{path}' must point to a dictionary")

        keys = [k for k in subdata if k.startswith(prefix)]
        keys.sort()

        list_arrays = []
        for k in keys:
            entry = subdata[k]
            coords = []
            for field_name, expected_type in fields_schema.items():
                if field_name not in entry:
                    raise KeyError(f"Missing field '{field_name}' in '{path}:{k}'")
                value = entry[field_name]
                if not isinstance(value, expected_type):
                    raise TypeError(
                        f"Field '{path}:{k}:{field_name}' must be {expected_type.__name__}, "
                        f"but got {type(value).__name__} with value {value!r}"
                    )
                coords.append(value)
            list_arrays.append(np.array(coords, dtype=float))
        fixed_values[attr_name] = np.array(list_arrays)

        
    obj = target_class(**fixed_values)    
        
    # --- 3️. Segment groups (with multi-mapping) ---
    extra_attrs = {}
    for group in segment_groups:
        path = group.get("path") or "" # <- ✅ allow empty
        target_segment_class = group["class"]
        fields_schema = group["fields"]
        attr_mapping = group["attr_mapping"] # group.get("attr_mapping", {})  # YAML name -> obj attr
        
        subdata = get_nested_value(data, path)
        if not isinstance(subdata, dict):
            raise TypeError(f"Dynamic group path '{path}' must point to a dictionary")

        for seg_name, seg_data in subdata.items():
            kwargs = {}
            for yaml_key, (attr_mapping_seg, expected_type) in fields_schema.items():
                if yaml_key not in seg_data:
                    raise KeyError(f"Missing '{yaml_key}' in segment '{seg_name}'")
                value = seg_data[yaml_key]
                if not isinstance(value, expected_type):
                    raise TypeError(
                        f"Segment field '{yaml_key}' in '{seg_name}' must be {expected_type.__name__}"
                    )
                kwargs[attr_mapping_seg] = value

            # Create the segment object and store by name
            mapped_names = attr_mapping.get(seg_name, seg_name)
            segment_obj = target_segment_class(name=seg_name, **kwargs)
            
            # Handle multiple attribute targets
            if isinstance(mapped_names, (list, tuple)):
                for obj_attr_name in mapped_names:
                    extra_attrs[obj_attr_name] = copy.deepcopy(segment_obj)
            else:
                obj_attr_name = mapped_names
                extra_attrs[obj_attr_name] = segment_obj

            
        # --- 5. Dynamically attach segment attributes ---
        for name, segment_obj in extra_attrs.items():
            setattr(obj, name, segment_obj)



    # --- 3. Instantiate final object ---
    return obj

