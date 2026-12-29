"""YDLidar-SDK 윈도우 시리얼 쓰기 패치 (라이다 명령이 안 나가던 문제).
사용: python fix_win_serial_write.py <YDLidar-SDK 폴더>\\core\\serial\\impl\\windows\\win_serial.cpp  -> SDK 를 다시 빌드
"""
import re,sys
p=sys.argv[1] if len(sys.argv)>1 else r'core\serial\impl\windows\win_serial.cpp'
s=open(p,newline='',encoding='latin-1').read()
nl='\r\n' if '\r\n' in s else '\n'
pat=re.compile(r'  ::ZeroMemory\(&writeCompletionOverlapped.*?return \(int\)\(bytes_written\);',re.S)
new=nl.join([
'  ::ZeroMemory(&writeCompletionOverlapped, sizeof(writeCompletionOverlapped));',
'  writeCompletionOverlapped.hEvent = ::CreateEvent(NULL, TRUE, FALSE, NULL);',
'  bytes_written = 0;',
'  BOOL ok = ::WriteFile(fd_, data, static_cast<DWORD>(length), &bytes_written,',
'                        &writeCompletionOverlapped);',
'  if (!ok && ::GetLastError() == ERROR_IO_PENDING)',
'    ok = ::GetOverlappedResult(fd_, &writeCompletionOverlapped, &bytes_written, TRUE);',
'  if (writeCompletionOverlapped.hEvent) ::CloseHandle(writeCompletionOverlapped.hEvent);',
'  if (!ok) return 0;',
'  return (int)(bytes_written);'])
s2,c=pat.subn(lambda m:new,s,count=1)
print('patched OK' if c==1 else 'NOT FOUND')
if c==1: open(p,'w',newline='',encoding='latin-1').write(s2)
