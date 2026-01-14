# RAG Chatbot Frontend

React components for the Physical AI textbook chatbot interface.

## Components

- **ChatButton**: Floating chat button in bottom-right corner
- **ChatWindow**: Main chat interface with message history
- **ChatMessage**: Individual message display with sources
- **ChatInput**: Text input with character count and validation

## Integration with Docusaurus

Add to your Docusaurus theme:

```jsx
// src/theme/Root.js
import React from 'react';
import { ChatButton } from '../components/ChatButton';
import { ChatWindow } from '../components/ChatWindow';

export default function Root({children}) {
  const [isOpen, setIsOpen] = React.useState(false);
  const [selectedText, setSelectedText] = React.useState(null);

  React.useEffect(() => {
    const handleSelection = () => {
      const selection = window.getSelection();
      const text = selection.toString().trim();
      setSelectedText(text || null);
    };

    document.addEventListener('mouseup', handleSelection);
    return () => document.removeEventListener('mouseup', handleSelection);
  }, []);

  return (
    <>
      {children}
      <ChatButton
        onClick={() => setIsOpen(true)}
        hasSelectedText={!!selectedText}
      />
      {isOpen && (
        <ChatWindow
          isOpen={isOpen}
          onClose={() => setIsOpen(false)}
          onMinimize={() => setIsOpen(false)}
          selectedText={selectedText}
          onClearSelection={() => setSelectedText(null)}
        />
      )}
    </>
  );
}
```

## Configuration

Update the API URL in `ChatWindow.tsx`:

```typescript
const API_URL = process.env.REACT_APP_API_URL || 'http://localhost:8000';

const response = await fetch(`${API_URL}/v1/chat`, {
  // ...
});
```

## Styling

All components include CSS modules for styling. Customize colors and layout by editing the `.css` files.

## Features

- ✅ Session persistence with localStorage
- ✅ Message history
- ✅ Source citations with links
- ✅ Selected text mode
- ✅ Responsive design (mobile, tablet, desktop)
- ✅ Loading indicators
- ✅ Error handling
- ✅ Character count validation
- ✅ RTL support for Urdu (future)

## Development

```bash
npm install
npm start
```

## Build

```bash
npm run build
```

## Deploy to Vercel

```bash
vercel
```

Or connect your GitHub repository to Vercel dashboard.
