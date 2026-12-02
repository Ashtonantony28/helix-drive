function tf = bdIsLoaded(name)
R = mock_sl('state'); tf = strcmp(R.model, name);
end
