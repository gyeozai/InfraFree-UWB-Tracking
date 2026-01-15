#!/usr/bin/env python3
"""
===================================================================
                    WebSocket Server for Cart Tracking
===================================================================

Function: Acts as the WebSocket server on the laptop side
- Receives UWB distance data from ESP32-A (Anchor Master)
- Receives commands from the HTML control interface
- Forwards messages to the corresponding devices

How to run:
    python websocket_server.py

Dependencies:
    pip install websockets

===================================================================
"""

import asyncio
import websockets
import json
from datetime import datetime

# Connected clients
clients = {
    'esp32': None,
    'laptop': None
}

# Server settings
HOST = '0.0.0.0'  # Listen on all network interfaces
PORT = 8765

def log(message, level='INFO'):
    """Output timestamped log"""
    timestamp = datetime.now().strftime('%H:%M:%S.%f')[:-3]
    print(f"[{timestamp}] [{level}] {message}")

async def handler(websocket):
    """Handle WebSocket connection"""
    client_type = None
    client_ip = websocket.remote_address[0]
    log(f"New connection from {client_ip}")
    
    try:
        async for message in websocket:
            try:
                data = json.loads(message)
                msg_type = data.get('type', '')
                
                # Handle initialization message
                if msg_type == 'hello':
                    device = data.get('device', 'unknown')
                    if device == 'ESP32-A':
                        clients['esp32'] = websocket
                        client_type = 'esp32'
                        log(f"ESP32-A connected from {client_ip}", 'SUCCESS')
                        await websocket.send(json.dumps({
                            'type': 'welcome',
                            'message': 'ESP32-A registered'
                        }))
                    elif device == 'laptop':
                        clients['laptop'] = websocket
                        client_type = 'laptop'
                        log(f"Laptop/Browser connected from {client_ip}", 'SUCCESS')
                        await websocket.send(json.dumps({
                            'type': 'welcome',
                            'message': 'Laptop registered'
                        }))
                
                # Handle distance data (ESP32 → Laptop)
                elif msg_type == 'distances':
                    d_A = data.get('d_A')
                    d_B = data.get('d_B')
                    d_C = data.get('d_C')
                    log(f"Distances: A={d_A}, B={d_B}, C={d_C}")
                    
                    # Forward to Laptop
                    if clients['laptop']:
                        await clients['laptop'].send(message)
                
                # Handle mode switch (Laptop → ESP32)
                elif msg_type == 'mode':
                    mode = data.get('mode')
                    log(f"Mode switch: {mode}", 'CMD')
                    
                    # Forward to ESP32
                    if clients['esp32']:
                        await clients['esp32'].send(message)
                
                # Handle Manual command (Laptop → ESP32)
                elif msg_type == 'cmd':
                    cmd = data.get('cmd')
                    log(f"Manual command: {cmd}", 'CMD')
                    
                    # Forward to ESP32
                    if clients['esp32']:
                        await clients['esp32'].send(message)
                
                # Handle Auto-Follow control command (Laptop → ESP32)
                elif msg_type == 'ctrl':
                    distance = data.get('distance')
                    heading_error = data.get('heading_error')
                    log(f"Auto control: dist={distance:.3f}, heading={heading_error:.1f}", 'CTRL')
                    
                    # Forward to ESP32
                    if clients['esp32']:
                        await clients['esp32'].send(message)
                
                else:
                    log(f"Unknown message type: {msg_type}")
                    
            except json.JSONDecodeError:
                log(f"Invalid JSON: {message}", 'ERROR')
                
    except websockets.exceptions.ConnectionClosed:
        log(f"Connection closed: {client_ip}")
    finally:
        # Clean up connection
        if client_type == 'esp32':
            clients['esp32'] = None
            log("ESP32-A disconnected", 'WARN')
        elif client_type == 'laptop':
            clients['laptop'] = None
            log("Laptop disconnected", 'WARN')

async def main():
    """Start WebSocket server"""
    log("=" * 60)
    log("Cart Tracking WebSocket Server")
    log("=" * 60)
    log(f"Starting server on ws://{HOST}:{PORT}")
    log("Waiting for connections...")
    log("-" * 60)
    
    async with websockets.serve(handler, HOST, PORT):
        await asyncio.Future()  # Run forever

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        log("\nServer stopped by user", 'WARN')

