import ast
import os

def extract_functions_from_file(filepath):
    try:
        with open(filepath, 'r', encoding='utf-8') as f:
            content = f.read()
        
        tree = ast.parse(content)
        functions = []
        
        for node in ast.walk(tree):
            if isinstance(node, ast.FunctionDef):
                docstring = ast.get_docstring(node) or 'No description available'
                docstring = docstring.split('\n')[0][:150]
                functions.append({
                    'name': node.name,
                    'docstring': docstring,
                    'is_private': node.name.startswith('_'),
                    'line': node.lineno
                })
        
        return functions
    except Exception as e:
        print(f'Error parsing {filepath}: {e}')
        return []

def main():
    files_to_process = [
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/main/main.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/main/hand.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/main/handPipeline.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/main/bluetoothUtils.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/main/axisDisplay.py'
    ]

    for filepath in files_to_process:
        print(f'\n=== {os.path.basename(filepath)} ===')
        functions = extract_functions_from_file(filepath)
        for func in functions:
            print(f"{func['name']}: {func['docstring']}")

    print("\n\n=== PalmTesting Folder ===")
    
    files_to_process_debug = [
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/PalmTesting/mainDebug.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/PalmTesting/handDebug.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/PalmTesting/handPipelineDebug.py',
        'h:/Y4 S2/Skripsie/SkripsieCode/Python Files/RoboticHand/PalmTesting/bluetoothUtilsDebug.py'
    ]
    
    for filepath in files_to_process_debug:
        print(f'\n=== {os.path.basename(filepath)} ===')
        functions = extract_functions_from_file(filepath)
        for func in functions:
            print(f"{func['name']}: {func['docstring']}")

if __name__ == "__main__":
    main()